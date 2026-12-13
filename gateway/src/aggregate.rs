//! Aggregating a key's samples between sends (see [`ServerBuilder::aggregate`](crate::ServerBuilder::aggregate)).

use anyhow::Result;
use std::sync::Arc;

/// Picks the keys to aggregate and starts an [`Aggregator`] for each, for a key published faster than it is worth
/// sending: transforms at 1 kHz go as one message an interval with every edge's latest, a counter as its sum, a map
/// as its changes since the last send. Applies to subscriptions without an `encoding` (raw bytes).
pub trait SampleAggregate: Send + Sync {
    /// Whether this aggregates `key`'s samples (the full zenoh key). Asked once per key and subscription.
    fn applies(&self, key: &str) -> bool;

    /// A new aggregator for `key`, one per key and subscription, kept for the subscription's life.
    fn start(&self, key: &str) -> Box<dyn Aggregator>;
}

/// One subscription's view of one key: it sees every sample as it arrives and makes the message sent in its place
/// at most `max_hz` times a second. It lives as long as the subscription, so what it sent last can be its baseline
/// (deltas). A `reliable` subscription delivers every message it makes; a lossy one may lose some, which a delta
/// encoding has to allow for.
///
/// Both run while the subscription's queue is locked, so they should be cheap.
pub trait Aggregator: Send {
    /// Takes in a sample's payload as published. An error sends that sample on its own, as published.
    fn add(&mut self, payload: &[u8]) -> Result<()>;

    /// The message to send now for what was added since the last one, or None to send nothing this time. An error
    /// is logged and sends nothing.
    fn take(&mut self) -> Result<Option<Vec<u8>>>;
}

/// A registered aggregate and the most often a key it applies to may send.
#[derive(Clone)]
pub(crate) struct KeyAggregate {
    pub aggregate: Arc<dyn SampleAggregate>,
    pub max_hz: f64,
}
