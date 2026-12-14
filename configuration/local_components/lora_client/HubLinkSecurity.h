#pragma once
// HubLinkSecurity.h -- the hub's MAC-2 (security) sublayer.
//
// Stage S2 of the MAC separation refactor (docs/mac-separation-layering-plan.md,
// review docs/mac-review-2026-10-16.md sections 5.2/5.3/6). Everything the hub
// does with keys lives here, and nothing else in lora_client touches PSA:
//   * K_root (SHA-256 of the fleet key phrase, first 16 B) and K_auth (CMAC KDF),
//     the LOGIN/REGISTER MICs;
//   * the per-session K_enc/K_mac derivation (CMAC KDF over session id, node
//     nonce, hub and node address);
//   * Encrypt-then-CMAC: the downlink CTR seal, the per-copy downlink retag, the
//     uplink CMAC verify and CTR decrypt.
// SessionKeyStore is the SINGLE owner of every peer's session state (session
// id = base nonce, live K_enc/K_mac, generation, key epoch,
// installed session id). It replaces the listener members k_enc_key_id_,
// k_mac_key_id_, session_generation_, installed_session_id_ and the five static
// maps s_k_enc_map, s_k_mac_map, s_session_generation_map,
// s_seal_generation_map and the session-id map.
//
// The API speaks mac::MacHdr + bytes (MacSap.h), never protobuf: lora_client
// decodes the protobuf header into a MacHdr (refusing values that do not fit,
// see toMacHdr in lora_client.cpp) and packs/unpacks the payloads itself.
//
// HUB-ONLY (not vendored). The node's mirror is its own LinkSecurity.
//
// RULES THAT MOVED HERE INTACT (do not relax):
//   * keys_mutex_ (was s_session_keys_mutex) is taken only by the seal and the
//     retag (and by install/clear/forget and the accessors, which never call out
//     while holding it); the key id and the generation are READ AND USED inside
//     it -- a destroyed volatile key's slot id can be reused, so reading the id
//     and calling PSA after releasing could MAC under another session's key.
//   * Nothing in this unit logs (the callers log, outside any lock).
//   * The retag path builds its CMAC input on the stack: no heap, no virtual call
//     (H-1 measures it per copy).
//   * The session id lives with the keys under keys_mutex_ and is read inside
//     the seal/retag lock, so a frame's CTR block / MAC prefix and its key are
//     always from one consistent state. PSA-internal locks are only ever taken
//     inside keys_mutex_, so there is no lock-order cycle.
//   * The generation is a monotonically increasing per-peer counter, never
//     reused (key ids are); a clear keeps it, forget (listener destroyed) drops it.
//     A frame is bound to the KEY EPOCH instead (FrameSeal), which also moves on
//     a clear, so a copy sealed before a fresh LOGIN challenge is refused too.

#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>

#include <psa/crypto.h>

#include "esphome/components/lora_client/FrameCrypto.h"
#include "esphome/components/lora_client/MacSap.h"

namespace mac2
{

static constexpr size_t kRootKeyBytes = 16;
static constexpr size_t kTagBytes     = framecrypto::kSessionCmacTagBytes;

// Which keys ONE sealed frame belongs to (S4, closes review F4). Travels with
// the frame (TxPolicy::seal_binding, the queued buffer) to the tracker, whose
// per-copy CopySealer call is refused once the peer's keys have moved on: the
// key epoch moves on every install AND every clear, so a frame sealed before a
// re-login is never tagged after it, however many frames are sealed since.
struct FrameSeal
{
    bool      sealed{false};   // false: a plaintext frame, no sealer
    mac::Addr peer{0};
    uint32_t  key_epoch{0};
    // MAC wire v1 only: the frame's tag is a K_AUTH MIC (LOGIN), recomputed per
    // copy because it covers the raw BURST_IDX/BURST_CNT bytes.
    bool      kauth{false};
    // A room-group frame (AUTH = GROUP, concept section 5): `peer` is the GROUP id
    // (the SUBNET byte) and `key_epoch` the group KEY ID, so a copy is retagged only
    // under the very key it was sealed with; a rotated key makes it stale.
    bool      group{false};
    // The opaque 64-bit value MAC-0 stores with the frame and hands back to
    // LinkSecurity::copySealerV1 as its ctx (a pointer to it). Bit 62 is the
    // K_AUTH marker.
    uint64_t binding() const
    {
        return sealed ? ((1ull << 63) | (kauth ? (1ull << 62) : 0ull) |
                         (group ? (1ull << 61) : 0ull) |
                         ((uint64_t) peer << 32) | key_epoch)
                      : 0;
    }
    static FrameSeal fromBinding(uint64_t b)
    {
        FrameSeal f;
        f.sealed    = (b >> 63) != 0;
        f.kauth     = f.sealed && ((b >> 62) & 1u) != 0;
        f.group     = f.sealed && ((b >> 61) & 1u) != 0;
        f.peer      = static_cast<mac::Addr>((b >> 32) & 0xFF);
        f.key_epoch = static_cast<uint32_t>(b & 0xFFFFFFFFu);
        return f;
    }
};

// The two session keys of one peer (or one unverified candidate).
struct KeyPair
{
    psa_key_id_t enc{PSA_KEY_ID_NULL};
    psa_key_id_t mac{PSA_KEY_ID_NULL};
    bool complete() const { return enc != PSA_KEY_ID_NULL && mac != PSA_KEY_ID_NULL; }
    bool hasEnc() const { return enc != PSA_KEY_ID_NULL; }
};

// The single owner of every peer's MAC-2 session state. One per hub process
// (lora_client is MULTI_CONF; the tracker's retag up-call reaches it through
// the listener until S4).
class SessionKeyStore
{
public:
    // -- session id (the LOGIN's base nonce, input of the CTR block and KDF) --
    // Held with the keys under keys_mutex_. A CHANGED id moves the key epoch,
    // so no frame sealed under the previous id is retagged under the new one
    // (review HB7); setting the same id again moves nothing.
    void setSessionId(mac::Addr peer, uint32_t session_id);
    // False when the peer has no entry; an entry holding 0 is found with 0.
    bool sessionId(mac::Addr peer, uint32_t *out) const;

    // -- live keys -----------------------------------------------------------
    // Install verified keys as the peer's live session: destroys the previous
    // ones, records session_id as installed, bumps the generation. Takes
    // ownership of `keys`.
    void install(mac::Addr peer, uint32_t session_id, const KeyPair &keys);
    // Destroy the peer's live keys (and so every frame sealed under them: the key
    // epoch moves). Keeps the session id and the generation counter.
    void clearKeys(mac::Addr peer);
    // Drop everything held for the peer (its listener is going away).
    void forget(mac::Addr peer);

    KeyPair  liveKeys(mac::Addr peer) const;
    uint32_t generation(mac::Addr peer) const;
    uint32_t installedSessionId(mac::Addr peer) const;
    // The peer's current key epoch (0 when it has no entry). Moves on every
    // install and clear; what a FrameSeal and an FCNT reservation bind to.
    uint32_t keyEpoch(mac::Addr peer) const;
    // Burst copies refused because their frame was sealed under keys the peer
    // no longer holds (I3 / F4).
    uint32_t staleDrops(mac::Addr peer) const;

    // Test seams (characterization of the stale/failed retag rungs and of the
    // session-opening candidate decision).
    void setInstalledSessionIdForTest(mac::Addr peer, uint32_t session_id);
    void setMacKeyForTest(mac::Addr peer, psa_key_id_t id);

private:
    friend class LinkSecurity;
    struct Keys
    {
        KeyPair  live{};
        uint32_t generation{0};            // per peer, monotonic, never reused
        uint32_t installed_session_id{0};  // the session id `live` was derived for
        uint32_t key_epoch{0};             // moves on install, clear and a new session id
        uint32_t stale_drops{0};           // copies refused as stale
        uint32_t session_id{0};            // the LOGIN base nonce (CTR block, MAC prefix)
        bool     has_session_id{false};
    };
    mutable std::mutex                keys_mutex_;      // keys_
    std::map<mac::Addr, Keys>         keys_;
};

class LinkSecurity
{
public:
    // The hub's one instance (and its SessionKeyStore).
    static LinkSecurity &hub();
    SessionKeyStore &store() { return store_; }

    // -- K_root / K_auth (LOGIN and REGISTER) ----------------------------------
    static bool deriveRootKey(uint8_t out[kRootKeyBytes]);
    // Idempotent; derives K_auth from K_root on first use.
    bool initAuthKey();
    // Test seam (S8 shared vectors fix K_auth): swap the K_auth handle; returns
    // the previous one so the test can restore it. No ownership transfer.
    psa_key_id_t swapAuthKeyForTest(psa_key_id_t id)
    {
        const psa_key_id_t old = auth_key_;
        auth_key_ = id;
        return old;
    }

    // -- session keys ----------------------------------------------------------
    // Derive (never install) K_enc/K_mac for (session_id, node_nonce, hub, node).
    bool deriveCandidate(mac::Addr hub, mac::Addr node, uint32_t session_id,
                         uint32_t node_nonce, KeyPair *out);
    static void destroy(KeyPair &keys);

    // -- downlink --------------------------------------------------------------
    enum class Seal : uint8_t { Ok, FcntSpent, NoSession, NoKey, Failed };

    enum class Retag : uint8_t { Ok, FcntSpent, NoSession, Stale, Failed };


    // -- uplink ----------------------------------------------------------------
    enum class Verify : uint8_t { Ok, NoKeys, NoMem, BadTag };
    // CTR-decrypt a verified uplink into `pt` (ct_len bytes).
    bool decryptUplink(const mac::MacHdr &hdr, uint32_t session_id, const KeyPair &keys,
                       const uint8_t *ct, size_t ct_len, uint8_t *pt);

    // For tests: CTR under the peer's CURRENT K_enc (proves hub and node landed on
    // bit-identical keys; opaque PSA ids cannot be compared).
    bool ctrEncryptForTest(mac::Addr peer, const uint8_t iv[16], const uint8_t *in, size_t len,
                           uint8_t *out);

    // -- MAC wire v1 (S8, docs/mac-wire-format.md section 4) -------------------
    // Every v1 tag is CMAC-8 over macwire::buildMacInputPrefix(dir, id) followed
    // by frame[0 .. L-8): every transmitted byte except the tag. `frame` below is
    // always a whole v1 frame whose header is already encoded; L includes the
    // tag.
    //
    // AUTH = SESSION downlink: CTR-encrypt the body in place under the dst's
    // K_enc (CTR block: session id, dst, FCNT, block 0), then
    // tag under its K_mac. dst and FCNT are read from the encoded header.
    Seal sealFrameV1(uint8_t *frame, size_t hdr_len, size_t body_len, FrameSeal *seal);
    // AUTH = K_AUTH (LOGIN down, REGISTER up): the tag at L-8. sealFrame marks
    // *seal as a K_AUTH frame so MAC-0 recomputes it per copy.
    bool authFrameV1(bool downlink, uint8_t *frame, size_t len, FrameSeal *seal);
    bool verifyAuthFrameV1(bool downlink, const uint8_t *frame, size_t len);
    // AUTH = SESSION uplink: the tag BEFORE any decryption (decryptUplink then
    // decrypts the body with hdr.src / hdr.fcnt, unchanged).
    Verify verifyUplinkV1(uint32_t session_id, const KeyPair &keys, const uint8_t *frame,
                          size_t len);
    // One stamped burst copy's tag: `bytes` = the copy's frame[0 .. L-8).
    Retag retagFrameV1(const FrameSeal &seal, const mac::MacHdr &copy, const uint8_t *bytes,
                       size_t n, uint8_t tag[kTagBytes]);
    // The mac::CopySealer MAC-0 calls per v1 copy (ct/ct_len = the copy's bytes
    // before the tag). SESSION frames are bound to the key epoch they were sealed under; K_AUTH frames
    // use K_auth.
    static bool copySealerV1(void *ctx, const mac::MacHdr &copy, const uint8_t *bytes,
                             size_t n, uint8_t tag[8]);
    // (AUTH = FLEET, the GridBeacon tag, is the management unit's: mac_mgmt.cpp.)

    // -- room groups (AUTH = GROUP, concept section 5) -------------------------
    // The room's K_gmac imported ONCE into a PSA slot (never per copy). A second call
    // for the same group replaces the key (rotation) and destroys the old slot.
    bool     installGroupKey(uint8_t group_id, uint32_t key_id, const uint8_t key[16]);
    void     removeGroupKey(uint8_t group_id);
    uint32_t groupKeyId(uint8_t group_id) const;   // 0 = no key
    // Tag a whole group frame in place (its header already encoded; the last 8 bytes
    // are the tag room). The body stays plaintext. NoKey: no key for h.subnet.
    Seal     sealGroupFrameV1(uint8_t *frame, size_t len, FrameSeal *seal);

private:
    bool authTagV1_(bool downlink, const uint8_t *bytes, size_t n, uint8_t (&tag)[kTagBytes]);
    Retag macUnderKeyLock_(const FrameSeal &seal, const uint8_t *bytes, size_t n,
                           uint8_t (&out)[kTagBytes]);
    Retag retagGroup_(const FrameSeal &seal, const mac::MacHdr &copy, const uint8_t *bytes,
                      size_t n, uint8_t (&out)[kTagBytes]);
    struct GroupSlot
    {
        uint32_t     key_id{0};
        psa_key_id_t key{PSA_KEY_ID_NULL};
    };
    mutable std::mutex           group_mutex_;
    std::map<uint8_t, GroupSlot> groups_;
    SessionKeyStore store_;
    psa_key_id_t    auth_key_{PSA_KEY_ID_NULL};
};

}  // namespace mac2
