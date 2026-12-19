//! Boot-time bank selection (D-013, D-017): bank A if it verifies, else
//! bank B, else safe mode. Banks are modelled as the firmware sees them:
//! a blob at the start of a flash sector, the rest erased (0xFF).

use coxswain_manifest::{Bank, CompiledManifest, ReadError, Selection};

const EXAMPLE: &str = include_str!("example.toml");
const RUDDERBOAT: &str = include_str!("rudderboat.toml");
// Test key only, as in golden.rs; key custody is parked.
const SEED: &[u8] = include_bytes!("test_key.seed");

/// The H7 bank size: one 128 KiB flash sector.
const BANK_LEN: usize = 128 * 1024;

fn seed() -> [u8; 32] {
    SEED.try_into().expect("seed file is 32 bytes")
}

fn key() -> [u8; 32] {
    coxswain_manifest::public_key(&seed())
}

fn blob(source: &str) -> Vec<u8> {
    let manifest = coxswain_manifest::compile(source).expect("manifest compiles");
    coxswain_manifest::write(&manifest, &seed())
}

fn erased() -> Vec<u8> {
    vec![0xFF; BANK_LEN]
}

fn bank(blob: &[u8]) -> Vec<u8> {
    let mut bank = erased();
    bank[..blob.len()].copy_from_slice(blob);
    bank
}

/// Payload byte flipped: the CRC catches it before the signature is checked.
fn bad_crc(mut blob: Vec<u8>) -> Vec<u8> {
    blob[20] ^= 0x01;
    blob
}

/// Last signature byte flipped: framing and CRC intact, signature not.
fn bad_signature(mut blob: Vec<u8>) -> Vec<u8> {
    *blob.last_mut().unwrap() ^= 0x01;
    blob
}

/// `coxswain_manifest::select`, checking its contract on every call: the
/// manifest slot is filled exactly when a bank is active.
#[track_caller]
fn select_with_manifest(
    a: &[u8],
    b: &[u8],
    key: &[u8; 32],
) -> (Selection, Option<CompiledManifest>) {
    // Start from a stale value: select must overwrite or clear it.
    let mut manifest = Some(coxswain_manifest::compile(RUDDERBOAT).unwrap());
    let selection = coxswain_manifest::select(a, b, key, &mut manifest);
    assert_eq!(
        manifest.is_some(),
        matches!(selection, Selection::Active { .. }),
        "manifest slot filled exactly when a bank is active"
    );
    (selection, manifest)
}

#[track_caller]
fn select(a: &[u8], b: &[u8], key: &[u8; 32]) -> Selection {
    select_with_manifest(a, b, key).0
}

#[track_caller]
fn expect_active(selection: Selection, bank: Bank, a_rejected: Option<ReadError>) -> [u8; 32] {
    match selection {
        Selection::Active {
            bank: got,
            a_rejected: got_rejected,
            hash,
            ..
        } => {
            assert_eq!(got, bank);
            assert_eq!(got_rejected, a_rejected);
            hash
        }
        Selection::SafeMode { a, b } => {
            panic!("expected bank {bank:?}, got safe mode (a: {a}, b: {b})")
        }
    }
}

#[test]
fn bank_a_wins_when_it_verifies() {
    let a = blob(EXAMPLE);
    let (selection, manifest) = select_with_manifest(&bank(&a), &bank(&blob(RUDDERBOAT)), &key());
    assert_eq!(
        manifest.unwrap(),
        coxswain_manifest::compile(EXAMPLE).unwrap(),
        "bank A's manifest, not bank B's"
    );
    let hash = expect_active(selection, Bank::A, None);
    // The hash covers the blob alone, not the erased tail of the bank.
    assert_eq!(hash, coxswain_manifest::manifest_hash(&a));
}

#[test]
fn erased_bank_a_falls_back_to_b() {
    let b = blob(EXAMPLE);
    let hash = expect_active(
        select(&erased(), &bank(&b), &key()),
        Bank::B,
        Some(ReadError::BadMagic),
    );
    assert_eq!(hash, coxswain_manifest::manifest_hash(&b));
}

#[test]
fn bad_crc_in_bank_a_falls_back_to_b() {
    expect_active(
        select(
            &bank(&bad_crc(blob(EXAMPLE))),
            &bank(&blob(EXAMPLE)),
            &key(),
        ),
        Bank::B,
        Some(ReadError::BadCrc),
    );
}

/// D-017: a bad signature is handled exactly as a bad CRC.
#[test]
fn bad_signature_in_bank_a_falls_back_to_b() {
    expect_active(
        select(
            &bank(&bad_signature(blob(EXAMPLE))),
            &bank(&blob(EXAMPLE)),
            &key(),
        ),
        Bank::B,
        Some(ReadError::BadSignature),
    );
}

/// A well-formed blob signed by someone else is a substitution, the case
/// the signature exists for.
#[test]
fn blob_signed_with_another_key_is_rejected() {
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let foreign = coxswain_manifest::write(&manifest, &[7u8; 32]);
    expect_active(
        select(&bank(&foreign), &bank(&blob(EXAMPLE)), &key()),
        Bank::B,
        Some(ReadError::BadSignature),
    );
}

#[test]
fn header_claiming_more_than_the_bank_is_truncated() {
    let mut a = blob(EXAMPLE);
    a[6..10].copy_from_slice(&(BANK_LEN as u32).to_le_bytes());
    expect_active(
        select(&bank(&a), &bank(&blob(EXAMPLE)), &key()),
        Bank::B,
        Some(ReadError::Truncated),
    );
}

#[test]
fn neither_bank_verifying_is_safe_mode() {
    match select(&erased(), &bank(&bad_crc(blob(EXAMPLE))), &key()) {
        Selection::SafeMode { a, b } => {
            assert_eq!(a, ReadError::BadMagic);
            assert_eq!(b, ReadError::BadCrc);
        }
        Selection::Active { bank, .. } => panic!("expected safe mode, got bank {bank:?}"),
    }
}

#[test]
fn bank_shorter_than_a_header_is_truncated() {
    let tiny = [0u8; 4];
    match select(&tiny, &tiny, &key()) {
        Selection::SafeMode { a, b } => {
            assert_eq!(a, ReadError::Truncated);
            assert_eq!(b, ReadError::Truncated);
        }
        Selection::Active { bank, .. } => panic!("expected safe mode, got bank {bank:?}"),
    }
}
