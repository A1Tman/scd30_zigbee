/* Host test for main/components/zigbee_ota/ota_element_parser.c.
 * Run with tests/run_host_tests.ps1. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ota_element_parser.h"

static int failures = 0;

#define CHECK(cond) \
    do { \
        if (!(cond)) { \
            printf("FAIL %s:%d: %s\n", __func__, __LINE__, #cond); \
            failures++; \
        } \
    } while (0)

#define IMAGE_SIZE 1000

static size_t make_element(uint8_t *out, uint16_t tag, uint32_t announced, size_t actual)
{
    out[0] = (uint8_t)tag;
    out[1] = (uint8_t)(tag >> 8);
    for (int i = 0; i < 4; i++) {
        out[2 + i] = (uint8_t)(announced >> (8 * i));
    }
    for (size_t i = 0; i < actual; i++) {
        out[OTA_ELEMENT_HEADER_LEN + i] = (uint8_t)(i * 7 + 3);
    }
    return OTA_ELEMENT_HEADER_LEN + actual;
}

/* Feeds `stream` in blocks of `block` bytes; returns the image bytes collected. */
static size_t feed_all(ota_element_parser_t *p, const uint8_t *stream, size_t len, size_t block, uint8_t *image, bool *ok)
{
    size_t total = 0;
    *ok = true;
    for (size_t off = 0; off < len && *ok; off += block) {
        const uint8_t *part;
        size_t part_len;
        size_t n = len - off < block ? len - off : block;
        *ok = ota_element_parser_feed(p, stream + off, n, &part, &part_len);
        if (*ok && part_len > 0) {
            memcpy(image + total, part, part_len);
            total += part_len;
        }
    }
    return total;
}

static void test_any_block_size(void)
{
    static uint8_t stream[OTA_ELEMENT_HEADER_LEN + IMAGE_SIZE], image[IMAGE_SIZE];
    size_t len = make_element(stream, OTA_ELEMENT_TAG_IMAGE, IMAGE_SIZE, IMAGE_SIZE);
    for (size_t block = 1; block <= len; block++) {
        ota_element_parser_t p;
        bool ok;
        ota_element_parser_reset(&p, IMAGE_SIZE);
        CHECK(!ota_element_parser_complete(&p));
        size_t got = feed_all(&p, stream, len, block, image, &ok);
        CHECK(ok && got == IMAGE_SIZE && ota_element_parser_complete(&p));
        CHECK(memcmp(image, stream + OTA_ELEMENT_HEADER_LEN, IMAGE_SIZE) == 0);
    }
}

static void test_incomplete_is_not_complete(void)
{
    static uint8_t stream[OTA_ELEMENT_HEADER_LEN + IMAGE_SIZE], image[IMAGE_SIZE];
    size_t len = make_element(stream, OTA_ELEMENT_TAG_IMAGE, IMAGE_SIZE, IMAGE_SIZE);
    ota_element_parser_t p;
    bool ok;
    ota_element_parser_reset(&p, IMAGE_SIZE);
    feed_all(&p, stream, len - 1, 50, image, &ok);
    CHECK(ok && !ota_element_parser_complete(&p));
}

static void test_trailing_data_is_ignored(void)
{
    static uint8_t stream[OTA_ELEMENT_HEADER_LEN + IMAGE_SIZE + 40], image[IMAGE_SIZE + 40];
    size_t len = make_element(stream, OTA_ELEMENT_TAG_IMAGE, IMAGE_SIZE, IMAGE_SIZE + 40);
    ota_element_parser_t p;
    bool ok;
    ota_element_parser_reset(&p, IMAGE_SIZE);
    size_t got = feed_all(&p, stream, len, 50, image, &ok);
    CHECK(ok && got == IMAGE_SIZE && ota_element_parser_complete(&p));
}

static void test_bad_headers_are_refused(void)
{
    static uint8_t stream[OTA_ELEMENT_HEADER_LEN + 20], image[64];
    const struct { uint16_t tag; uint32_t size; } bad[] = {
        {0x0001, 20},                       /* Not a firmware image */
        {OTA_ELEMENT_TAG_IMAGE, 0},         /* Empty */
        {OTA_ELEMENT_TAG_IMAGE, IMAGE_SIZE + 1},    /* Does not fit */
        {OTA_ELEMENT_TAG_IMAGE, 0xFFFFFFFF},
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        size_t len = make_element(stream, bad[i].tag, bad[i].size, 20);
        ota_element_parser_t p;
        bool ok;
        ota_element_parser_reset(&p, IMAGE_SIZE);
        size_t got = feed_all(&p, stream, len, 4, image, &ok);
        CHECK(!ok && got == 0 && !ota_element_parser_complete(&p));

        /* Stays refused, and works again after a reset */
        const uint8_t *part;
        size_t part_len;
        CHECK(!ota_element_parser_feed(&p, stream, 10, &part, &part_len) && part == NULL && part_len == 0);
        ota_element_parser_reset(&p, IMAGE_SIZE);
        len = make_element(stream, OTA_ELEMENT_TAG_IMAGE, 20, 20);
        got = feed_all(&p, stream, len, 4, image, &ok);
        CHECK(ok && got == 20 && ota_element_parser_complete(&p));
    }
}

static void test_empty_blocks(void)
{
    ota_element_parser_t p;
    const uint8_t *part;
    size_t part_len;
    ota_element_parser_reset(&p, IMAGE_SIZE);
    CHECK(ota_element_parser_feed(&p, NULL, 0, &part, &part_len) && part == NULL && part_len == 0);
    CHECK(!ota_element_parser_complete(&p));
}

static void test_versions(void)
{
    uint32_t v = 0;
    CHECK(ota_version_from_string("1.1.0", &v) && v == 0x00010100);
    CHECK(ota_version_from_string("1.0.20", &v) && v == 0x00010014);
    CHECK(ota_version_from_string("255.255.255", &v) && v == 0x00FFFFFF);
    const char *bad[] = {"", "1", "1.1", "1.1.", "1.1.0.0", "1.1.0-dirty", "v1.1.0", "1..0", "1.256.0", "1.0001.0", " 1.1.0"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        v = 42;
        CHECK(!ota_version_from_string(bad[i], &v) && v == 42);
    }
    CHECK(!ota_version_from_string(NULL, &v));
}

int main(void)
{
    const struct { const char *name; void (*run)(void); } tests[] = {
        {"image is extracted for every block size", test_any_block_size},
        {"incomplete download is not complete", test_incomplete_is_not_complete},
        {"data after the image is ignored", test_trailing_data_is_ignored},
        {"bad element headers are refused", test_bad_headers_are_refused},
        {"empty blocks are harmless", test_empty_blocks},
        {"version text to file version", test_versions},
    };
    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        int before = failures;
        tests[i].run();
        printf("%s - %s\n", failures == before ? "ok" : "NOT OK", tests[i].name);
    }
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
