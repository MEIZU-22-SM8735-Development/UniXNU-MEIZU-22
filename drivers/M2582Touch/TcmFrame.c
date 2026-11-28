// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Config-driven touch-report decoding; see TcmFrame.h for what is grounded and what is pending.
#include "TcmFrame.h"

bool tcm_read_bits(const uint8_t *payload, size_t bytes, size_t bit_offset, uint8_t bits,
                   uint32_t *value)
{
    uint32_t out = 0;
    size_t consumed = 0;

    if (payload == NULL || value == NULL || bits == 0 || bits > 32) {
        return false;
    }
    if (bit_offset + bits > bytes * 8) {
        return false;
    }
    // LSB first inside each byte, fields packed from the least significant bit up: the reference
    // driver shifts each byte right by the bit offset, masks the low bits still wanted, and appends
    // them at the current shift.
    while (consumed < bits) {
        size_t byte_offset = (bit_offset + consumed) / 8;
        unsigned bit_in_byte = (unsigned)((bit_offset + consumed) % 8);
        unsigned available = 8u - bit_in_byte;
        unsigned take = available < (bits - consumed) ? available : (unsigned)(bits - consumed);
        uint8_t byte = (uint8_t)(payload[byte_offset] >> bit_in_byte);
        byte = (uint8_t)(byte & (0xffu >> (8u - take)));
        out |= (uint32_t)byte << consumed;
        consumed += take;
    }
    *value = out;
    return true;
}


TcmResult tcm_message_parse(const uint8_t *buffer, size_t length, TcmMessage *message)
{
    uint16_t declared;

    if (buffer == NULL || message == NULL) {
        return TCM_BAD_ARGUMENT;
    }
    if (length < TCM_MESSAGE_HEADER) {
        return TCM_SHORT_MESSAGE;
    }
    // struct syna_tcm_message_header: marker, code, length[2] little endian.
    if (buffer[0] != TCM_MESSAGE_MARKER) {
        return TCM_BAD_MARKER;
    }
    message->code = buffer[1];
    declared = (uint16_t)((uint16_t)buffer[2] | ((uint16_t)buffer[3] << 8));
    message->length = declared;
    message->is_report = message->code >= TCM_REPORT_IDENTIFY;
    if ((size_t)declared > TCM_MAX_REPORT) {
        return TCM_PAYLOAD_TOO_LARGE;
    }
    if ((size_t)declared + TCM_MESSAGE_HEADER > length) {
        return TCM_SHORT_MESSAGE;
    }
    message->payload = buffer + TCM_MESSAGE_HEADER;
    // A response (not a report) carries its status in the code byte; only idle and ok pass.
    if (!message->is_report && message->code != TCM_STATUS_OK && message->code != TCM_STATUS_IDLE) {
        return TCM_BAD_STATUS;
    }
    return TCM_OK;
}

size_t tcm_default_report_config(TcmEntity *config, size_t capacity)
{
    static const TcmEntity wanted[] = {
        { TOUCH_NUM_OF_ACTIVE_OBJECTS, 8 },
        { TOUCH_FOREACH_ACTIVE_OBJECT, 0 },
        { TOUCH_OBJECT_N_INDEX, 4 },
        { TOUCH_OBJECT_N_CLASSIFICATION, 4 },
        { TOUCH_OBJECT_N_X_POSITION, 12 },
        { TOUCH_OBJECT_N_Y_POSITION, 12 },
        { TOUCH_FOREACH_END, 0 },
        { TOUCH_END, 0 },
    };
    size_t count = sizeof wanted / sizeof wanted[0];

    if (config == NULL || capacity < count) {
        return 0;
    }
    for (size_t i = 0; i < count; i++) {
        config[i] = wanted[i];
    }
    return count;
}

TcmResult tcm_report_decode(const TcmEntity *config, size_t config_length,
                            const uint8_t *payload, size_t payload_bytes,
                            TcmReport *report)
{
    size_t index = 0, offset = 0;
    size_t foreach_start = 0;
    uint8_t objects = 0;
    bool in_foreach_active = false, in_foreach_object = false;

    if (config == NULL || report == NULL || payload == NULL) {
        return TCM_BAD_ARGUMENT;
    }
    if (config_length == 0 || config_length > TCM_MAX_ENTITIES || payload_bytes > TCM_MAX_REPORT) {
        return TCM_BAD_CONFIG;
    }
    for (size_t i = 0; i < TCM_MAX_OBJECTS; i++) {
        report->objects[i].present = false;
    }
    report->count = 0;
    report->active_objects = 0;
    report->has_active_count = false;
    report->truncated = false;

    while (index < config_length) {
        // Each entity carries its own width, so the pair is one element, not two.
        uint8_t code = config[index].code;

        switch (code) {
        case TOUCH_END:
            index++;
            return TCM_OK;

        case TOUCH_FOREACH_ACTIVE_OBJECT:
            index++;
            foreach_start = index;
            in_foreach_active = true;
            in_foreach_object = false;
            objects = 0;
            if (report->count == 0 && report->has_active_count) {
                objects = 0;   // the body starts at the first object again
            }
            continue;

        case TOUCH_FOREACH_OBJECT:
            index++;
            foreach_start = index;
            in_foreach_object = true;
            in_foreach_active = false;
            objects = 0;
            continue;

        case TOUCH_FOREACH_END: {
            bool repeat;
            index++;
            if (in_foreach_active) {
                // Bounded by the count the report carried; without one, by the payload as far as it
                // goes, which is what the reference driver does.
                if (report->has_active_count) {
                    objects++;
                    repeat = objects < report->active_objects;
                } else {
                    repeat = offset < payload_bytes * 8;
                    if (repeat) {
                        objects++;
                    }
                }
            } else if (in_foreach_object) {
                objects++;
                repeat = objects < TCM_MAX_OBJECTS;
            } else {
                repeat = false;
            }
            if (repeat && objects < TCM_MAX_OBJECTS) {
                index = foreach_start;
                if (report->count < objects) {
                    report->count = objects;
                }
            } else {
                if (objects > report->count) {
                    report->count = objects;
                }
                in_foreach_active = in_foreach_object = false;
            }
            continue;
        }

        case TOUCH_PAD_TO_NEXT_BYTE:
            index++;
            offset = (offset + 7u) / 8u * 8u;
            continue;

        default:
            break;
        }

        // Every other entity carries a width and a value; a width outside 1..32 is a broken config.
        {
            uint8_t bits = config[index].bits;
            if (bits == 0 || bits > 32) {
                return TCM_BAD_CONFIG;
            }
            uint32_t value = 0;
            bool read;
            index++;
            read = tcm_read_bits(payload, payload_bytes, offset, bits, &value);
            if (!read) {
                report->truncated = true;
                return TCM_OK;
            }
            offset += bits;

            if (code == TOUCH_NUM_OF_ACTIVE_OBJECTS) {
                report->active_objects = (uint8_t)(value > 255u ? 255u : value);
                report->has_active_count = true;
            } else if (objects < TCM_MAX_OBJECTS) {
                TcmObject *object = &report->objects[objects];
                switch (code) {
                case TOUCH_OBJECT_N_INDEX:
                    object->id = (uint8_t)value;
                    object->present = true;
                    break;
                case TOUCH_OBJECT_N_CLASSIFICATION:
                    object->classification = (uint8_t)value;
                    break;
                case TOUCH_OBJECT_N_X_POSITION:
                    object->x = (int32_t)value;
                    break;
                case TOUCH_OBJECT_N_Y_POSITION:
                    object->y = (int32_t)value;
                    break;
                default:
                    break;
                }
                if (report->count <= objects) {
                    report->count = (uint8_t)(objects + 1);
                }
            }
        }
    }
    return TCM_OK;
}

uint8_t tcm_command_enable_report(void)
{
    return TCM_CMD_ENABLE_REPORT;
}

uint8_t tcm_command_disable_report(void)
{
    return TCM_CMD_DISABLE_REPORT;
}
