/**
 * @file ota_element_parser.c
 * @brief Extracts the firmware image from the Zigbee OTA data stream
 */

#include "ota_element_parser.h"

#include <string.h>

void ota_element_parser_reset(ota_element_parser_t *parser, uint32_t max_size)
{
    memset(parser, 0, sizeof(*parser));
    parser->max_size = max_size;
}

bool ota_element_parser_feed(ota_element_parser_t *parser, const uint8_t *block, size_t block_len,
                             const uint8_t **image, size_t *image_len)
{
    *image = NULL;
    *image_len = 0;

    if (parser->failed) {
        return false;
    }
    if (block == NULL || block_len == 0) {
        return true;
    }

    // The element header can be split across blocks.
    while (parser->header_len < OTA_ELEMENT_HEADER_LEN && block_len > 0) {
        parser->header[parser->header_len++] = *block++;
        block_len--;

        if (parser->header_len == OTA_ELEMENT_HEADER_LEN) {
            const uint8_t *h = parser->header;
            uint16_t tag = (uint16_t)(h[0] | (h[1] << 8));
            parser->image_size = (uint32_t)h[2] | ((uint32_t)h[3] << 8) |
                                 ((uint32_t)h[4] << 16) | ((uint32_t)h[5] << 24);
            if (tag != OTA_ELEMENT_TAG_IMAGE || parser->image_size == 0 ||
                parser->image_size > parser->max_size) {
                parser->failed = true;
                return false;
            }
        }
    }

    // Anything after the image (further elements) is ignored.
    size_t remaining = parser->image_size - parser->received;
    if (block_len > remaining) {
        block_len = remaining;
    }
    if (block_len > 0) {
        *image = block;
        *image_len = block_len;
        parser->received += (uint32_t)block_len;
    }
    return true;
}

bool ota_element_parser_complete(const ota_element_parser_t *parser)
{
    return !parser->failed && parser->header_len == OTA_ELEMENT_HEADER_LEN &&
           parser->received == parser->image_size;
}

bool ota_version_from_string(const char *text, uint32_t *version)
{
    if (text == NULL) {
        return false;
    }

    uint32_t result = 0;
    for (int part = 0; part < 3; part++) {
        uint32_t value = 0;
        int digits = 0;
        while (*text >= '0' && *text <= '9') {
            value = value * 10 + (uint32_t)(*text++ - '0');
            if (++digits > 3) {
                return false;
            }
        }
        if (digits == 0 || value > 255) {
            return false;
        }
        result = (result << 8) | value;

        if (*text++ != (part < 2 ? '.' : '\0')) {
            return false;
        }
    }

    *version = result;
    return true;
}
