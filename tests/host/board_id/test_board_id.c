/* SPDX-License-Identifier: MIT */
/* Host test of the image identity check (boards/stm32/nucleo_g491re/App/board_id.h). Built once per
 * device macro: each build accepts only its own DEV_ID, whatever the revision, and refuses the other. */
#include "test_harness.h"

#include "board_id.h"

#include <stdint.h>

#define DEV_G474 0x469u
#define DEV_G491 0x479u

#if defined(STM32G474xx)
#define OWN DEV_G474
#define OTHER DEV_G491
#else
#define OWN DEV_G491
#define OTHER DEV_G474
#endif

static const uint32_t revisions[] = {0x1000u, 0x1001u, 0x2000u, 0x2001u, 0x2002u, 0x2003u, 0x0000u, 0xFFFFu};

static void test_own_device_runs(void)
{
    uint32_t i;

    CHECK(BOARD_DEV_ID == OWN);
    for (i = 0u; i < sizeof revisions / sizeof revisions[0]; ++i) {
        CHECK(board_id_matches((revisions[i] << 16) | OWN));
    }
}

static void test_other_device_refused(void)
{
    uint32_t i;

    for (i = 0u; i < sizeof revisions / sizeof revisions[0]; ++i) {
        CHECK(!board_id_matches((revisions[i] << 16) | OTHER));
    }
}

static void test_other_ids_refused(void)
{
    uint32_t id;
    uint32_t accepted = 0u;

    /* Every 12-bit DEV_ID but the own one is refused: 0x468 (category 2), 0, 0xFFF, neighbours. */
    for (id = 0u; id <= 0xFFFu; ++id) {
        if (board_id_matches(0x20010000u | id)) {
            accepted++;
            CHECK(id == OWN);
        }
    }
    CHECK(accepted == 1u);
    CHECK(!board_id_matches(0x468u));
    CHECK(!board_id_matches(0x00000000u));
    CHECK(!board_id_matches(0xFFFFFFFFu));
}

static void test_reserved_bits_ignored(void)
{
    /* Bits 15:12 are reserved; only DEV_ID[11:0] identifies the device (RM0440 47.6.1). */
    CHECK(board_id_matches(0x0000F000u | OWN));
}

int main(void)
{
    RUN(test_own_device_runs);
    RUN(test_other_device_refused);
    RUN(test_other_ids_refused);
    RUN(test_reserved_bits_ignored);
    return TEST_END();
}
