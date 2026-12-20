# coxswain's patch to zenoh-nostd

Upstream: https://github.com/eclipse-zenoh/zenoh-nostd, crate
`crates/zenoh-nostd` at rev 9e12ae802efab42d75b2ecd71c9b77fcff817e55. The
sibling crates (zenoh-proto, zenoh-sansio, zenoh-derive) are used unpatched
from that rev. `Cargo.toml` is rewritten to resolve upstream's workspace
inheritance; the sources differ only where marked `coxswain patch`:

1. **Query attachments.** `QueryableQuery` and
   `FixedCapacityQueryableQuery` carry the query's attachment, which the
   wire layer already decoded (`Query::attachment`), and expose it as
   `attachment()`. The conn node reads Keelson's `caller` from it (D-041).
   Files: `src/api/query.rs`, `src/api/session/run.rs`.
2. **Subscriber undeclare.** `Subscriber::undeclare` is public and returns
   instead of reaching upstream's `todo!` for the channel form. The conn
   node undeclares a station's streams when the mapping changes.
   File: `src/api/session/sub.rs`.

Drop this patch once upstream offers both.
