/* The card port of hal/log_store.h on the real FatFs and a RAM disk: files, limits, and power cuts
 * at every phase of a session (D-154 item 5). The last test leaves card_cut.rlg for
 * tools/ride_log_dump.py (ctest ride_log_dump_cut). */
#include "hal/fatfs/diskio_sd.h"
#include "hal/fatfs/log_store_fatfs.h"
#include "hal/log_store.h"
#include "hal/sd_block.h"
#include "ram_sd.h"
#include "services/log_block.h"
#include "services/log_format.h"

#include "ff.h"

#include <stdio.h>
#include <string.h>
#include <unity.h>

#define CUT_RUNS 200u
#define CORRUPT_RUNS 1500u

_Static_assert(LOG_STORE_BLOCK_BYTES == LOG_BLOCK_BYTES, "the store writes whole log blocks");

static FATFS reader;
static uint8_t block[LOG_BLOCK_BYTES];
static uint8_t back[LOG_BLOCK_BYTES];

static void format(void)
{
    static uint8_t work[4096];
    ram_sd_reset();
    TEST_ASSERT_TRUE(diskio_sd_start());
    TEST_ASSERT_EQUAL_INT(FR_OK, f_mkfs("", FM_FAT32, 4096u, work, sizeof work));
    (void)ram_sd_lowest_write();
}

void setUp(void)
{
    format();
}
void tearDown(void)
{
    ram_sd_power_on();
    ram_sd_remove(false);
    hal_log_store_close();
}

static bool write_block(uint32_t session, uint32_t seq, bool last)
{
    uint8_t payload[LOG_REC_DID_BYTES] = {0};
    log_block_begin(block, seq * 1000u, 0u);
    log_put_u32(payload, seq);
    for (uint32_t i = 0u; i < 300u; i++) {
        (void)log_block_append(block, (seq == 0u && i == 0u) ? LOG_REC_META : LOG_REC_DID, seq * 1000u, payload,
                               (seq == 0u && i == 0u) ? 0u : sizeof payload);
    }
    log_block_seal(block, session, seq, 0u, last);
    return hal_log_store_write(block, sizeof block);
}

static uint32_t open_session(void)
{
    uint32_t session = 0u;
    TEST_ASSERT_TRUE(hal_log_store_open(&session));
    return session;
}

static void mount_reader(void)
{
    TEST_ASSERT_TRUE(diskio_sd_start());
    TEST_ASSERT_EQUAL_INT(FR_OK, f_mount(&reader, "", 1u));
}

static const char* name_of(uint32_t session)
{
    static char name[16];
    (void)snprintf(name, sizeof name, "R%07u.RLG", (unsigned)session);
    return name;
}

static uint32_t size_of(uint32_t session)
{
    FILINFO info;
    return (f_stat(name_of(session), &info) == FR_OK) ? info.fsize : UINT32_MAX;
}

/* Valid blocks in order from the start, as a reader counts them; *bad: the block behind them is
 * neither the end mark nor the end of the file. */
static uint32_t readable_blocks(uint32_t session, bool* bad)
{
    static const uint8_t zero[4];
    FIL f;
    UINT got = 0u;
    uint32_t n = 0u;
    *bad = false;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, name_of(session), FA_READ));
    while ((f_read(&f, back, sizeof back, &got) == FR_OK) && (got == sizeof back)) {
        if (!log_block_valid(back) || (log_get_u32(&back[LOG_OFF_SESSION]) != session) ||
            (log_get_u32(&back[LOG_OFF_SEQ]) != n)) {
            *bad = memcmp(back, zero, sizeof zero) != 0;
            break;
        }
        n++;
    }
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    return n;
}

/* The FAT read without FatFs: every file's chain is intact, holds the whole file and shares no
 * cluster with another. allow_short: the chain of this session may be shorter than its size (a cut
 * between the two writes of the truncation). Gives the number of used but unowned clusters. */
static uint32_t check_fat(uint32_t allow_short)
{
    static uint8_t owner[RAM_SD_SECTORS / 8u];
    uint32_t volume = 0u;
    uint32_t lost = 0u;
    const uint8_t* bpb = ram_sd_sector(0u);
    if (bpb[0] != 0xEBu) {
        volume = log_get_u32(&bpb[446 + 8]);
        bpb = ram_sd_sector(volume);
    }
    const uint32_t per_cluster = bpb[13];
    const uint32_t fat = volume + bpb[14] + ((uint32_t)bpb[15] << 8);
    const uint32_t data = fat + (bpb[16] * log_get_u32(&bpb[36]));
    const uint32_t clusters = (log_get_u32(&bpb[32]) - (data - volume)) / per_cluster;
    const uint32_t root = log_get_u32(&bpb[44]);
#define FAT_ENTRY(c) (log_get_u32(&ram_sd_sector(fat + ((c) / 128u))[((c) % 128u) * 4u]) & 0x0FFFFFFFu)
    memset(owner, 0, sizeof owner);
    owner[root] = 1u;
    TEST_ASSERT_GREATER_OR_EQUAL_HEX32(0x0FFFFFF8u, FAT_ENTRY(root)); /* one cluster is enough here */
    for (uint32_t e = 0u; e < per_cluster * 16u; e++) {
        const uint8_t* d = &ram_sd_sector(data + ((root - 2u) * per_cluster) + (e / 16u))[(e % 16u) * 32u];
        if (d[0] == 0u) {
            break;
        }
        if ((d[0] == 0xE5u) || (d[11] == 0x08u)) {
            continue;
        }
        const uint32_t size = log_get_u32(&d[28]);
        uint32_t c = (((uint32_t)d[21] << 24) | ((uint32_t)d[20] << 16) | ((uint32_t)d[27] << 8)) | d[26];
        uint32_t length = 0u;
        while ((c != 0u) && (c < 0x0FFFFFF8u)) {
            TEST_ASSERT_TRUE_MESSAGE((c >= 2u) && (c < clusters + 2u), "a chain leaves the volume");
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, owner[c], "two files share a cluster");
            owner[c] = 1u;
            length++;
            c = FAT_ENTRY(c);
            TEST_ASSERT_NOT_EQUAL_MESSAGE(0u, c, "a chain runs into a free cluster");
        }
        if (strncmp((const char*)d, name_of(allow_short), 8) != 0) {
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(size, length * per_cluster * HAL_SD_SECTOR_BYTES);
        }
    }
    for (uint32_t c = 2u; c < clusters + 2u; c++) {
        lost += ((FAT_ENTRY(c) != 0u) && (owner[c] == 0u)) ? 1u : 0u;
    }
    return lost;
}

static void test_a_closed_session_holds_exactly_its_blocks(void)
{
    const uint32_t session = open_session();
    TEST_ASSERT_EQUAL_UINT32(1u, session);
    for (uint32_t i = 0u; i < 5u; i++) {
        TEST_ASSERT_TRUE(write_block(session, i, i == 4u));
    }
    hal_log_store_close();
    hal_log_store_close(); /* harmless */
    mount_reader();
    bool bad = true;
    TEST_ASSERT_EQUAL_UINT32(5u * LOG_BLOCK_BYTES, size_of(1u));
    TEST_ASSERT_EQUAL_UINT32(5u, readable_blocks(1u, &bad));
    TEST_ASSERT_FALSE(bad);
    TEST_ASSERT_EQUAL_UINT32(0u, check_fat(0u)); /* the unused area is free again */
}

static void test_writing_never_touches_the_file_system(void)
{
    const uint32_t session = open_session();
    const uint32_t before = ram_sd_writes();
    (void)ram_sd_lowest_write();
    for (uint32_t i = 0u; i < 100u; i++) {
        TEST_ASSERT_TRUE(write_block(session, i, false));
    }
    TEST_ASSERT_EQUAL_UINT32(100u * 9u, ram_sd_writes() - before); /* block + end mark */
    const uint32_t lowest = ram_sd_lowest_write();
    mount_reader();
    /* FATs and root directory lie below the second data cluster, the file above */
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(reader.database + reader.csize, lowest);
}

static void test_a_session_number_follows_the_highest_on_the_card(void)
{
    static const char* const names[] = {"R0000041.RLG", "R0000007.RLG", "R00000X9.RLG", "NOTES.TXT", "RIDE.RLG"};
    FIL f;
    mount_reader();
    for (uint32_t i = 0u; i < sizeof names / sizeof names[0]; i++) {
        TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, names[i], FA_WRITE | FA_CREATE_NEW));
        TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    }
    TEST_ASSERT_EQUAL_UINT32(42u, open_session());
    uint32_t other = 0u;
    TEST_ASSERT_FALSE(hal_log_store_open(&other)); /* one at a time */
    hal_log_store_close();
    mount_reader();
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, "R9999999.RLG", FA_WRITE | FA_CREATE_NEW));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    TEST_ASSERT_FALSE(hal_log_store_open(&other)); /* no number left */
}

static void test_old_blocks_behind_the_data_are_never_read_as_new(void)
{
    /* Session 1 with 20 blocks, deleted on a PC; the new session 1 gets the same sectors. */
    uint32_t session = open_session();
    for (uint32_t i = 0u; i < 20u; i++) {
        TEST_ASSERT_TRUE(write_block(session, i, false));
    }
    hal_log_store_close();
    mount_reader();
    FILINFO info;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_stat(name_of(1u), &info));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_unlink(name_of(1u)));
    session = open_session();
    TEST_ASSERT_EQUAL_UINT32(1u, session);
    for (uint32_t i = 0u; i < 3u; i++) {
        TEST_ASSERT_TRUE(write_block(session, i, false));
    }
    ram_sd_cut_after(1u, 1u); /* no close: the file keeps its full size */
    hal_log_store_close();
    ram_sd_power_on();
    mount_reader();
    /* the old block 4 is really there, behind the end mark */
    const uint8_t* const old = ram_sd_sector(reader.database + reader.csize + (4u * 8u));
    TEST_ASSERT_EQUAL_HEX32(LOG_MAGIC, log_get_u32(old));
    TEST_ASSERT_EQUAL_UINT32(4u, log_get_u32(&old[LOG_OFF_SEQ]));
    bool bad = true;
    TEST_ASSERT_EQUAL_UINT32(3u, readable_blocks(1u, &bad));
    TEST_ASSERT_FALSE(bad);
}

static void test_a_full_file_refuses_the_next_block(void)
{
    const uint32_t session = open_session();
    for (uint32_t i = 0u; i < LOG_STORE_FILE_BLOCKS; i++) {
        TEST_ASSERT_FALSE(hal_log_store_full());
        TEST_ASSERT_TRUE(hal_log_store_write(block, sizeof block));
    }
    TEST_ASSERT_TRUE(hal_log_store_full());
    TEST_ASSERT_FALSE(write_block(session, 0u, false));
    TEST_ASSERT_TRUE(hal_log_store_full()); /* refused, the file is still open and good */
    hal_log_store_close();
    TEST_ASSERT_FALSE(hal_log_store_full());
    mount_reader();
    TEST_ASSERT_EQUAL_UINT32(LOG_STORE_FILE_BLOCKS * LOG_BLOCK_BYTES, size_of(1u));
    TEST_ASSERT_EQUAL_UINT32(0u, check_fat(0u));
}

static void test_a_fuller_card_gets_smaller_files_and_a_full_one_none(void)
{
    FIL f;
    uint32_t session = 0u;
    mount_reader();
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, "MAP.BIN", FA_WRITE | FA_CREATE_NEW));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_expand(&f, 200u * 1024u * 1024u, 1u));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    TEST_ASSERT_TRUE(hal_log_store_open(&session));
    mount_reader();
    TEST_ASSERT_EQUAL_UINT32(LOG_STORE_FILE_BLOCKS / 4u * LOG_BLOCK_BYTES, size_of(session));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_unlink(name_of(session)));
    uint32_t free_clusters = 0u;
    FATFS* fs = NULL;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_getfree("", &free_clusters, &fs));
    reader.last_clst = 0u;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, "MAP2.BIN", FA_WRITE | FA_CREATE_NEW));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_expand(&f, (free_clusters - LOG_STORE_FILE_MIN_BLOCKS / 2u) * 4096u, 1u));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&f));
    hal_log_store_close();
    TEST_ASSERT_FALSE(hal_log_store_open(&session));
    mount_reader();
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, size_of(session)); /* no empty file is left */
    TEST_ASSERT_EQUAL_UINT32(0u, check_fat(0u));
}

static void test_a_pulled_card_is_an_error_and_not_written_to_again(void)
{
    uint32_t session = open_session();
    TEST_ASSERT_TRUE(write_block(session, 0u, false));
    ram_sd_remove(true);
    TEST_ASSERT_FALSE(write_block(session, 1u, false));
    TEST_ASSERT_FALSE(hal_log_store_open(&session));
    ram_sd_remove(false);
    const uint32_t before = ram_sd_writes();
    TEST_ASSERT_FALSE(write_block(session, 1u, false)); /* it may be another card now */
    hal_log_store_close();
    TEST_ASSERT_EQUAL_UINT32(before, ram_sd_writes());
    TEST_ASSERT_TRUE(hal_log_store_open(&session));
    TEST_ASSERT_EQUAL_UINT32(2u, session);
    TEST_ASSERT_FALSE(hal_log_store_write(block, 512u)); /* whole blocks only */
}

static void test_a_card_without_a_file_system_is_refused(void)
{
    uint32_t session = 0u;
    ram_sd_reset();
    TEST_ASSERT_FALSE(hal_log_store_open(&session));
    TEST_ASSERT_EQUAL_UINT32(0u, ram_sd_writes()); /* never formatted by us */
    TEST_ASSERT_FALSE(hal_log_store_write(block, sizeof block));
}

static void test_a_torn_fat_entry_does_not_end_logging_on_the_card(void)
{
    uint32_t session = 0u;
    bool bad = true;
    mount_reader();
    for (uint32_t i = 1u; i <= LOG_STORE_BAD_FAT_SECTORS; i++) {
        ram_sd_sector(reader.fatbase + i)[40] = 1u; /* no cluster can have the number 1 */
    }
    TEST_ASSERT_TRUE(hal_log_store_open(&session));
    TEST_ASSERT_TRUE(write_block(session, 0u, true));
    hal_log_store_close();
    mount_reader();
    TEST_ASSERT_EQUAL_UINT32(1u, readable_blocks(session, &bad));
    ram_sd_sector(reader.fatbase + LOG_STORE_BAD_FAT_SECTORS + 1u)[40] = 1u; /* one too many */
    TEST_ASSERT_FALSE(hal_log_store_open(&session));
}

/* One complete session, then one with a cut at the n-th sector write, on sectors that still hold a
 * deleted session with the same number. Gives false when the session ended before the cut. */
static bool cut_run(uint32_t n, uint32_t seed)
{
    char what[48];
    (void)snprintf(what, sizeof what, "cut at write %u, seed %u", (unsigned)n, (unsigned)seed);
    format();
    uint32_t session = open_session();
    for (uint32_t i = 0u; i < 3u; i++) {
        TEST_ASSERT_TRUE(write_block(session, i, i == 2u));
    }
    hal_log_store_close();
    TEST_ASSERT_EQUAL_UINT32(2u, open_session());
    for (uint32_t i = 0u; i < 9u; i++) {
        TEST_ASSERT_TRUE(write_block(2u, i, false));
    }
    hal_log_store_close();
    mount_reader();
    TEST_ASSERT_EQUAL_INT(FR_OK, f_unlink(name_of(2u)));

    ram_sd_cut_after(n, seed);
    uint32_t acknowledged = 0u;
    const bool opened = hal_log_store_open(&session);
    while (opened && (acknowledged < 6u) && write_block(2u, acknowledged, acknowledged == 5u)) {
        acknowledged++;
    }
    hal_log_store_close();
    const bool was_cut = ram_sd_is_cut();
    ram_sd_power_on();

    mount_reader();
    bool bad = true;
    (void)check_fat(2u);
    TEST_ASSERT_EQUAL_UINT32(3u, readable_blocks(1u, &bad)); /* the earlier ride is untouched */
    TEST_ASSERT_FALSE(bad);
    if (opened) {
        const uint32_t n_read = readable_blocks(2u, &bad);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(acknowledged, n_read); /* nothing acknowledged is lost */
        /* the block that was being written may be whole or bad, nothing older follows */
        TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(acknowledged + 1u, n_read + (bad ? 1u : 0u), what);
    }
    /* and the card still takes the next ride */
    uint32_t next = 0u;
    TEST_ASSERT_TRUE_MESSAGE(hal_log_store_open(&next), what);
    TEST_ASSERT_GREATER_THAN_UINT32(1u, next);
    TEST_ASSERT_TRUE(write_block(next, 0u, true));
    hal_log_store_close();
    mount_reader();
    (void)check_fat(2u);
    TEST_ASSERT_EQUAL_UINT32(1u, readable_blocks(next, &bad));
    return was_cut;
}

static void test_REQ_LOG_CUT_a_power_cut_costs_one_block_and_never_the_card(void)
{
    /* Every sector write of the session once (open, the blocks, the close), then random cuts. */
    uint32_t n = 1u;
    while (cut_run(n, n)) {
        n++;
    }
    TEST_ASSERT_GREATER_THAN_UINT32(6u * 9u, n);
    for (uint32_t i = 0u; i < CUT_RUNS; i++) {
        (void)cut_run(1u + ((i * 7919u) % n), i + 1000u);
    }
}

static uint32_t random_state;
static uint32_t random_below(uint32_t limit)
{
    random_state = (random_state * 1664525u) + 1013904223u;
    return (random_state >> 8) % limit;
}

/* FatFs runs in the image without memory protection, so a damaged card may cost the log but must never
 * write outside its objects: the sanitizers watch, the result of each call does not matter. */
static void test_a_damaged_file_system_never_breaks_the_caller(void)
{
    static const uint8_t extreme[] = {0x00u, 0x01u, 0x7Fu, 0x80u, 0xFFu};
    uint32_t opened = 0u;
    random_state = 1u;
    format();
    for (uint32_t run = 0u; run < CORRUPT_RUNS; run++) {
        if ((run % 4u) == 0u) { /* let damage add up over a few sessions */
            format();
        }
        uint32_t session = 0u;
        if (hal_log_store_open(&session)) {
            (void)write_block(session, 0u, true);
            hal_log_store_close();
        }
        (void)f_mount(&reader, "", 0u);
        const uint32_t part = log_get_u32(&ram_sd_sector(0u)[446 + 8]);
        const uint32_t volume = (part < RAM_SD_SECTORS) ? part : 63u;
        const uint32_t fat = volume + ram_sd_sector(volume)[14];
        const uint32_t places[] = {0u, volume, volume + 1u, fat, fat + 1u, fat + 528u, fat + 529u};
        const uint32_t hits = 1u + random_below(6u);
        for (uint32_t i = 0u; i < hits; i++) {
            uint8_t* const s = ram_sd_sector(places[random_below(sizeof places / sizeof places[0])]);
            const uint32_t at = random_below((random_below(2u) == 0u) ? 96u : HAL_SD_SECTOR_BYTES);
            s[at] = (random_below(2u) == 0u) ? extreme[random_below(sizeof extreme)] : (uint8_t)random_below(256u);
        }
        if (hal_log_store_open(&session)) {
            opened++;
            (void)write_block(session, 0u, false);
            (void)write_block(session, 1u, true);
            hal_log_store_close();
        }
    }
    TEST_ASSERT_GREATER_THAN_UINT32(CORRUPT_RUNS / 10u, opened); /* the damage also gets past the mount */
    TEST_ASSERT_LESS_THAN_UINT32(CORRUPT_RUNS, opened);
}

static void test_leaves_a_cut_file_for_the_reader_tool(void)
{
    const uint32_t session = open_session();
    for (uint32_t i = 0u; i < 4u; i++) {
        TEST_ASSERT_TRUE(write_block(session, i, false));
    }
    mount_reader(); /* no close: as after a power cut */
    FILE* const out = fopen(CARD_CUT_FILE, "wb");
    TEST_ASSERT_NOT_NULL(out);
    FIL f;
    UINT got = 0u;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&f, name_of(session), FA_READ));
    for (uint32_t i = 0u; i < 10u; i++) { /* the start of the 100 MiB is enough */
        TEST_ASSERT_EQUAL_INT(FR_OK, f_read(&f, back, sizeof back, &got));
        TEST_ASSERT_EQUAL_UINT32(sizeof back, fwrite(back, 1u, got, out));
    }
    (void)f_close(&f);
    TEST_ASSERT_EQUAL_INT(0, fclose(out));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_closed_session_holds_exactly_its_blocks);
    RUN_TEST(test_writing_never_touches_the_file_system);
    RUN_TEST(test_a_session_number_follows_the_highest_on_the_card);
    RUN_TEST(test_old_blocks_behind_the_data_are_never_read_as_new);
    RUN_TEST(test_a_full_file_refuses_the_next_block);
    RUN_TEST(test_a_fuller_card_gets_smaller_files_and_a_full_one_none);
    RUN_TEST(test_a_pulled_card_is_an_error_and_not_written_to_again);
    RUN_TEST(test_a_card_without_a_file_system_is_refused);
    RUN_TEST(test_a_torn_fat_entry_does_not_end_logging_on_the_card);
    RUN_TEST(test_REQ_LOG_CUT_a_power_cut_costs_one_block_and_never_the_card);
    RUN_TEST(test_a_damaged_file_system_never_breaks_the_caller);
    RUN_TEST(test_leaves_a_cut_file_for_the_reader_tool);
    return UNITY_END();
}
