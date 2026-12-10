#ifndef TESTS_HOST_KEYOFF_PEER_H
#define TESTS_HOST_KEYOFF_PEER_H

/*
 * Test-only Pi 5 side of the shutdown frames. gen/ generates only the directions rt-core
 * uses (pack for 0x121, unpack for 0x122), so the peer's two inverse directions are built
 * here and every use is cross-checked against the generated function of the other direction:
 * a built ack must unpack to its inputs, and a decoded request must re-pack bit for bit.
 */

#include "platform.h"

#include <stdint.h>
#include <string.h>
#include <unity.h>

#define PEER_REQ_STATE_MASK 0x03u
#define PEER_REQ_REASON_MASK 0x0Fu
#define PEER_REQ_REASON_SHIFT 2u

static inline void keyoff_peer_ack(uint8_t data[PLATFORM_SHUTDOWN_ACK_LENGTH], uint8_t state, uint8_t id)
{
    struct platform_shutdown_ack_t back;
    (void)memset(data, 0, PLATFORM_SHUTDOWN_ACK_LENGTH);
    data[0] = (uint8_t)(state & 0x03u);
    data[1] = (uint8_t)(id & 0x0Fu);
    TEST_ASSERT_EQUAL_INT(0, platform_shutdown_ack_unpack_checked(&back, data, PLATFORM_SHUTDOWN_ACK_LENGTH));
    TEST_ASSERT_EQUAL_UINT8(state, back.shutdown_ack_state);
    TEST_ASSERT_EQUAL_UINT8(id, back.shutdown_ack_id);
}

static inline void keyoff_peer_decode_request(const uint8_t* data, struct platform_shutdown_request_t* m)
{
    uint8_t again[PLATFORM_SHUTDOWN_REQUEST_LENGTH];
    m->shutdown_request = (uint8_t)(data[0] & PEER_REQ_STATE_MASK);
    m->shutdown_reason = (uint8_t)((data[0] >> PEER_REQ_REASON_SHIFT) & PEER_REQ_REASON_MASK);
    m->shutdown_request_id = (uint8_t)(data[1] & 0x0Fu);
    m->shutdown_deadline = data[2];
    TEST_ASSERT_EQUAL_INT((int)PLATFORM_SHUTDOWN_REQUEST_LENGTH,
                          platform_shutdown_request_pack(again, m, sizeof again));
    TEST_ASSERT_EQUAL_MEMORY(data, again, sizeof again);
}

#endif /* TESTS_HOST_KEYOFF_PEER_H */
