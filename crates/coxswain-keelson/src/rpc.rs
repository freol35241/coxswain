//! Keelson's RPC conventions, for the interfaces Coxswain serves (D-041):
//! keys and liveliness per interface (§3.5), bare protobuf both ways (no
//! `core.Envelope`, unlike pub/sub), typed `ErrorResponse`s, and the `caller`
//! attachment (§3.8).

use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;

use prost::Message;
use zenoh::Wait;
use zenoh::bytes::ZBytes;
use zenoh::liveliness::LivelinessToken;
use zenoh::query::{Query, Queryable};

use crate::error::Error;
use crate::keys::{self, COXSWAIN};
use crate::proto::keelson::interfaces::ErrorResponse;

pub use crate::proto::keelson::interfaces::error_response::Code;

const ATTACHMENT_CALLER: &str = "caller";
const ATTACHMENT_OPERATOR: &str = "operator";

/// A station's own Keelson identity, `{entity_id}/{source_id}` (§3.8). A
/// claim: nothing on the bus authenticates it.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Caller(String);

impl Caller {
    /// `None` unless `text` is at least two chunks of lowercase letters,
    /// digits, `_`, `-` and `.`.
    pub fn parse(text: &str) -> Option<Self> {
        let valid_chunk = |chunk: &str| {
            !chunk.is_empty()
                && chunk
                    .bytes()
                    .all(|b| matches!(b, b'a'..=b'z' | b'0'..=b'9' | b'_' | b'-' | b'.'))
        };
        (text.contains('/') && text.split('/').all(valid_chunk)).then(|| Self(text.to_string()))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }

    pub fn entity_and_source(&self) -> (&str, &str) {
        self.0.split_once('/').expect("parse requires two chunks")
    }
}

/// The attachment naming the calling process, and the person at it if any.
pub fn caller_attachment(caller: &Caller, operator: Option<&str>) -> ZBytes {
    let mut map = HashMap::from([(ATTACHMENT_CALLER.to_string(), caller.0.clone())]);
    if let Some(operator) = operator {
        map.insert(ATTACHMENT_OPERATOR.to_string(), operator.to_string());
    }
    zenoh_ext::z_serialize(&map)
}

/// An attachment that does not decode is no attachment (§3.8). That includes
/// one that makes zenoh-ext 1.10 panic: it allocates whatever length the
/// sender claims. One large enough to fail the allocation still aborts the
/// process, which nothing here can catch (D-041).
fn decode_attachment(query: &Query) -> HashMap<String, String> {
    let Some(attachment) = query.attachment() else {
        return HashMap::new();
    };
    catch_unwind(AssertUnwindSafe(|| zenoh_ext::z_deserialize(attachment)))
        .ok()
        .and_then(Result::ok)
        .unwrap_or_default()
}

/// One RPC in flight. It may be kept and answered later, from any thread.
/// Dropped unanswered, it refuses: a served procedure is never silent (§3.6).
pub struct Call {
    query: Query,
    answered: bool,
    /// The key this procedure is served on. A caller may address every
    /// responder with a wildcard (§3.7), so the query's own key does not say
    /// who answered.
    key: Arc<str>,
    caller: Option<Caller>,
    operator: Option<String>,
}

impl Call {
    fn new(query: Query, key: Arc<str>) -> Self {
        let mut attachment = decode_attachment(&query);
        Self {
            query,
            answered: false,
            key,
            caller: attachment
                .get(ATTACHMENT_CALLER)
                .and_then(|c| Caller::parse(c)),
            operator: attachment
                .remove(ATTACHMENT_OPERATOR)
                .filter(|o| !o.is_empty()),
        }
    }

    /// Who claims to be calling, if the call says so validly.
    pub fn caller(&self) -> Option<&Caller> {
        self.caller.as_ref()
    }

    /// The person at the caller. For the record only: nothing may be granted
    /// or refused on it (§3.8).
    pub fn operator(&self) -> Option<&str> {
        self.operator.as_deref()
    }

    /// The request. No payload is an empty message, as protobuf encodes one.
    pub fn request<M: Message + Default>(&self) -> Result<M, Error> {
        let bytes = self
            .query
            .payload()
            .map(|p| p.to_bytes())
            .unwrap_or_default();
        Ok(M::decode(bytes.as_ref())?)
    }

    pub fn reply(mut self, response: &impl Message) {
        self.answered = true;
        // A failed reply means the caller is already gone; nothing to do.
        let _ = self
            .query
            .reply(&*self.key, response.encode_to_vec())
            .wait();
    }

    pub fn refuse(mut self, code: Code, why: &str) {
        self.send_error(code, why);
    }

    fn send_error(&mut self, code: Code, why: &str) {
        self.answered = true;
        let response = ErrorResponse {
            error_description: why.to_string(),
            code: code as i32,
        };
        let _ = self.query.reply_err(response.encode_to_vec()).wait();
    }
}

impl Drop for Call {
    fn drop(&mut self) {
        if self.answered {
            return;
        }
        if std::thread::panicking() {
            self.send_error(Code::Internal, "internal error");
        } else {
            self.send_error(Code::Unavailable, "not handled");
        }
    }
}

/// One Keelson interface being served. Dropping it stops serving.
pub struct Interface {
    // Dropped first, so the token never advertises what no longer answers.
    _token: LivelinessToken,
    _queryables: Vec<Queryable<()>>,
}

/// Serves `interface` (`emergency_stop/v1`) under the `coxswain` producer.
/// Each procedure comes with its handler; the list must be the whole
/// interface (§3.6). The interface token is declared last, so presence implies
/// every procedure answers (§5).
///
/// A handler must not block. It runs on the thread that receives everything
/// on its link, an emergency stop included, so it decodes and queues, and the
/// control loop answers. One that panics is refused as `INTERNAL`: left to
/// unwind, the panic would end that thread and all reception with it.
pub fn serve<H>(
    session: &zenoh::Session,
    base_path: &str,
    entity_id: &str,
    interface: &str,
    procedures: impl IntoIterator<Item = (&'static str, H)>,
) -> Result<Interface, Error>
where
    H: Fn(Call) + Send + Sync + 'static,
{
    let mut queryables = Vec::new();
    for (procedure, handler) in procedures {
        let key: Arc<str> =
            keys::interface_rpc_key(base_path, entity_id, interface, procedure, COXSWAIN).into();
        let reply_key = key.clone();
        let queryable = session
            .declare_queryable(&*key)
            .complete(true)
            .callback(move |query| {
                let call = Call::new(query, reply_key.clone());
                // The unwinding drops the call, which refuses it.
                let _ = catch_unwind(AssertUnwindSafe(|| handler(call)));
            })
            .wait()?;
        queryables.push(queryable);
    }
    let token = session
        .liveliness()
        .declare_token(keys::interface_token_key(
            base_path, entity_id, interface, COXSWAIN,
        ))
        .wait()?;
    Ok(Interface {
        _token: token,
        _queryables: queryables,
    })
}

/// Keelson requires a served interface to answer every procedure (§3.6).
/// Checks `served` against the interface's proto, and that Keelson registers
/// the interface for that proto's service.
#[cfg(test)]
pub(crate) fn assert_whole_interface(interface: &str, proto: &str, served: &[&str]) {
    let word = |line: &str, keyword: &str| -> Option<String> {
        let rest = line.trim().strip_prefix(keyword)?.trim_start();
        rest.split(|c: char| !(c.is_alphanumeric() || c == '_' || c == '.'))
            .next()
            .map(str::to_string)
    };
    let mut declared: Vec<String> = proto.lines().filter_map(|l| word(l, "rpc ")).collect();
    let mut served: Vec<String> = served.iter().map(|s| s.to_string()).collect();
    assert!(!declared.is_empty(), "no procedures found for {interface}");
    declared.sort();
    served.sort();
    assert_eq!(served, declared, "{interface}");

    let package = proto.lines().find_map(|l| word(l, "package ")).unwrap();
    let service = proto.lines().find_map(|l| word(l, "service ")).unwrap();
    let registered = include_str!("../protos/interfaces.yaml")
        .lines()
        .filter_map(|l| l.split_once(':'))
        .find(|(name, _)| *name == interface)
        .map(|(_, service)| service.trim());
    assert_eq!(registered, Some(&*format!("{package}.{service}")));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn caller_is_at_least_entity_and_source() {
        for ok in ["roc-gbg/console/2", "sv-aurora/nav", "a.b_c/0"] {
            assert_eq!(Caller::parse(ok).expect(ok).as_str(), ok);
        }
        for bad in [
            "",
            "roc-gbg",
            "/nav",
            "sv-aurora/",
            "a//b",
            "SV/nav",
            "a/*",
            "a/b c",
            "a/b\n",
            "å/b",
        ] {
            assert_eq!(Caller::parse(bad), None, "{bad:?}");
        }
    }

    /// Pins the zenoh-ext encoding: count, then length-prefixed key and value.
    /// Python's `zenoh.ext.z_serialize` (eclipse-zenoh 1.10.2) gives the same
    /// bytes.
    #[test]
    fn attachment_wire_format() {
        let caller = Caller::parse("a/b").unwrap();
        assert_eq!(
            caller_attachment(&caller, None).to_bytes().as_ref(),
            b"\x01\x06caller\x03a/b"
        );
    }
}
