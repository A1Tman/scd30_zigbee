/**
 * @file ota_element_parser.h
 * @brief Extracts the firmware image from the Zigbee OTA data stream
 *
 * The Zigbee stack strips the OTA file header and hands the rest over in small
 * blocks. What remains is a list of elements, each with a 6-byte header (tag
 * and length). This parser finds the firmware image element and returns its
 * bytes, however the blocks happen to be split. Plain C without ESP-IDF
 * dependencies, so it can be tested on the PC.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OTA_ELEMENT_HEADER_LEN   6
#define OTA_ELEMENT_TAG_IMAGE    0x0000

typedef struct {
    uint8_t header[OTA_ELEMENT_HEADER_LEN];
    uint8_t header_len;     /*!< Header bytes collected so far */
    uint32_t image_size;    /*!< Image size announced in the element header */
    uint32_t received;      /*!< Image bytes returned so far */
    uint32_t max_size;      /*!< Largest image that fits in the update partition */
    bool failed;
} ota_element_parser_t;

/**
 * @brief Prepare for a new download.
 * @param max_size Largest acceptable image in bytes.
 */
void ota_element_parser_reset(ota_element_parser_t *parser, uint32_t max_size);

/**
 * @brief Process one received block.
 * @param[out] image Start of the image bytes inside `block`, NULL if it holds none.
 * @param[out] image_len Number of image bytes.
 * @return false if the data is not a valid firmware image element.
 */
bool ota_element_parser_feed(ota_element_parser_t *parser, const uint8_t *block, size_t block_len,
                             const uint8_t **image, size_t *image_len);

/** @brief True once every byte of the image has been received. */
bool ota_element_parser_complete(const ota_element_parser_t *parser);

/**
 * @brief Convert "major.minor.patch" to the Zigbee file version 0x00MMmmpp.
 * @return false if the text is not three numbers from 0 to 255.
 */
bool ota_version_from_string(const char *text, uint32_t *version);
