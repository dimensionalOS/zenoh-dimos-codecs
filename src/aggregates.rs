//! Sample aggregates for [`ServerBuilder::aggregate`](zenoh_gateway::ServerBuilder::aggregate): a key published
//! faster than it is worth sending goes as one message an interval with the latest of everything in it.
//!
//! ```no_run
//! # async fn run() -> anyhow::Result<()> {
//! let mut builder = zenoh_gateway::Server::builder();
//! for (aggregate, max_hz) in zenoh_dimos_codecs::aggregates::all(zenoh_dimos_codecs::aggregates::DEFAULT_TF_MAX_HZ) {
//!     builder = builder.aggregate(aggregate, max_hz);
//! }
//! # Ok(())
//! # }
//! ```

use crate::utils::lcm::Lcm;
use anyhow::{Result, ensure};
use std::ops::Range;
use std::sync::Arc;
use zenoh_gateway::{Aggregator, SampleAggregate};

/// What transforms are sent at most, a second, unless a deployment says otherwise: above what a page draws, below the
/// kilohertz some publishers send at. `f64::INFINITY` sends every sample as published.
pub const DEFAULT_TF_MAX_HZ: f64 = 120.0;

/// dimos `tf2_msgs.TFMessage` (LCM over zenoh, keys ending `tf2_msgs.TFMessage`): each message sent is the latest
/// transform of every parent→child edge that came since the last, in the order each edge first came. A publisher
/// sending a few edges a message at 1 kHz reaches a page as one message an interval, never missing an edge that a
/// skipped sample carried.
pub struct DimosLcmTf;

const TF_FINGERPRINT: [u8; 8] = [0xc2, 0xb8, 0xa1, 0xc3, 0x3a, 0x89, 0x23, 0xec];
/// translation (x, y, z) and rotation (x, y, z, w), f64 each
const TRANSFORM_BYTES: usize = 7 * 8;

/// A transform's (parent, child) and where its bytes are.
type Edge = ((String, String), Range<usize>);

fn edges(payload: &[u8]) -> Result<Vec<Edge>> {
    let mut lcm = Lcm::new(payload, TF_FINGERPRINT, "tf2_msgs.TFMessage")?;
    let count = lcm.length()?;
    let mut edges = Vec::with_capacity(count.min(payload.len() / TRANSFORM_BYTES));
    for _ in 0..count {
        let start = lcm.position();
        let header = lcm.header()?;
        let child = lcm.string()?;
        lcm.take(TRANSFORM_BYTES)?;
        edges.push(((header.frame_id, child), start..lcm.position()));
    }
    ensure!(lcm.position() == payload.len(), "{} bytes after the transforms", payload.len() - lcm.position());
    Ok(edges)
}

impl SampleAggregate for DimosLcmTf {
    fn applies(&self, key: &str) -> bool {
        key.ends_with("tf2_msgs.TFMessage")
    }

    fn start(&self, _key: &str) -> Box<dyn Aggregator> {
        Box::new(LatestPerEdge::default())
    }
}

/// The transforms that came since the last send, the latest of each edge, in first-seen order.
#[derive(Default)]
struct LatestPerEdge {
    edges: Vec<((String, String), Vec<u8>)>,
}

impl Aggregator for LatestPerEdge {
    fn add(&mut self, payload: &[u8]) -> Result<()> {
        for (edge, range) in edges(payload)? {
            let bytes = payload[range].to_vec();
            match self.edges.iter_mut().find(|(existing, _)| *existing == edge) {
                Some(slot) => slot.1 = bytes,
                None => self.edges.push((edge, bytes)),
            }
        }
        Ok(())
    }

    fn take(&mut self) -> Result<Option<Vec<u8>>> {
        if self.edges.is_empty() {
            return Ok(None);
        }
        let mut out = TF_FINGERPRINT.to_vec();
        out.extend(i32::try_from(self.edges.len())?.to_be_bytes());
        for (_, bytes) in self.edges.drain(..) {
            out.extend(bytes);
        }
        Ok(Some(out))
    }
}

/// Every aggregate here and the most each may send a second, for `ServerBuilder::aggregate`: transforms at
/// `tf_max_hz` ([`DEFAULT_TF_MAX_HZ`] unless a deployment says otherwise; infinite sends every sample as published).
pub fn all(tf_max_hz: f64) -> Vec<(Arc<dyn SampleAggregate>, f64)> {
    vec![(Arc::new(DimosLcmTf), tf_max_hz)]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What one send carries after `messages` came in.
    fn aggregate(messages: &[&[u8]]) -> Result<Vec<u8>> {
        let mut aggregator = DimosLcmTf.start("dimos/tf/tf2_msgs.TFMessage");
        for message in messages {
            aggregator.add(message)?;
        }
        Ok(aggregator.take()?.expect("a message"))
    }

    fn string(out: &mut Vec<u8>, text: &str) {
        out.extend((text.len() as i32 + 1).to_be_bytes());
        out.extend(text.as_bytes());
        out.push(0);
    }

    /// A TFMessage of (parent, child, x) transforms, as dimos' `TFMessage.lcm_encode` writes it.
    fn tf(transforms: &[(&str, &str, f64)]) -> Vec<u8> {
        let mut out = TF_FINGERPRINT.to_vec();
        out.extend((transforms.len() as i32).to_be_bytes());
        for (seq, (parent, child, x)) in transforms.iter().enumerate() {
            out.extend((seq as i32 + 1).to_be_bytes());
            out.extend(12i32.to_be_bytes());
            out.extend(500_000_000i32.to_be_bytes());
            string(&mut out, parent);
            string(&mut out, child);
            for value in [*x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0] {
                out.extend(value.to_be_bytes());
            }
        }
        out
    }

    #[test]
    fn reads_what_dimos_writes() {
        // dimos TFMessage(Transform(world→base_link, (1, 2, 3)), Transform(base_link→lidar)).lcm_encode()
        let dimos = "c2b8a1c33a8923ec00000002000000010000000c1dcd650000000006776f726c64000000000a626173655f6c696e6b003ff0000000000000400000000000000040080000000000000000000000000000000000000000000000000000000000003ff0000000000000000000010000000c23c345ff0000000a626173655f6c696e6b00000000066c69646172000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000003ff0000000000000";
        let payload: Vec<u8> = (0..dimos.len()).step_by(2).map(|i| u8::from_str_radix(&dimos[i..i + 2], 16).unwrap()).collect();
        let edges: Vec<_> = edges(&payload).unwrap().into_iter().map(|(edge, _)| edge).collect();
        assert_eq!(edges, [("world".into(), "base_link".into()), ("base_link".into(), "lidar".into())]);
        assert_eq!(aggregate(&[&payload, &payload]).unwrap(), payload, "the same edges replace themselves");
    }

    #[test]
    fn keeps_the_latest_of_every_edge_in_first_seen_order() {
        let older = tf(&[("world", "odom", 1.0), ("odom", "base_link", 1.0)]);
        let newer = tf(&[("odom", "base_link", 2.0), ("base_link", "lidar", 2.0)]);
        let merged = aggregate(&[&older, &newer]).unwrap();
        let bytes = |message: &[u8], index: usize| message[edges(message).unwrap()[index].1.clone()].to_vec();
        let got: Vec<_> = edges(&merged).unwrap().into_iter().map(|(edge, range)| (edge, merged[range].to_vec())).collect();
        let edge = |parent: &str, child: &str| (parent.to_owned(), child.to_owned());
        assert_eq!(got, [
            (edge("world", "odom"), bytes(&older, 0)),
            (edge("odom", "base_link"), bytes(&newer, 0)),
            (edge("base_link", "lidar"), bytes(&newer, 1)),
        ]);
    }

    #[test]
    fn a_child_under_a_new_parent_is_another_edge() {
        let merged = aggregate(&[&tf(&[("map", "robot", 1.0)]), &tf(&[("odom", "robot", 2.0)])]).unwrap();
        assert_eq!(edges(&merged).unwrap().len(), 2);
    }

    #[test]
    fn refuses_what_is_not_a_tf_message() {
        let good = tf(&[("a", "b", 1.0)]);
        assert!(aggregate(&[&good[..good.len() - 1]]).is_err(), "truncated");
        let mut trailing = good.clone();
        trailing.push(0);
        assert!(aggregate(&[&trailing]).is_err(), "bytes after the transforms");
        let mut other = good.clone();
        other[0] ^= 1;
        assert!(aggregate(&[&other]).is_err(), "another type's fingerprint");
        assert!(DimosLcmTf.applies("dimos/tf/tf2_msgs.TFMessage") && !DimosLcmTf.applies("dimos/odom/nav_msgs.Odometry"));
    }

    #[test]
    fn each_send_carries_only_what_came_since_the_last() {
        let mut aggregator = DimosLcmTf.start("dimos/tf/tf2_msgs.TFMessage");
        aggregator.add(&tf(&[("world", "odom", 1.0), ("odom", "base_link", 1.0)])).unwrap();
        assert_eq!(edges(&aggregator.take().unwrap().unwrap()).unwrap().len(), 2);
        assert!(aggregator.take().unwrap().is_none(), "nothing came, nothing to send");
        aggregator.add(&tf(&[("odom", "base_link", 2.0)])).unwrap();
        assert_eq!(aggregator.take().unwrap().unwrap(), tf(&[("odom", "base_link", 2.0)]));
    }
}
