#include <stdio.h>
#include <string.h>
#include "Open_SAE_J1939/Open_SAE_J1939.h"

/* Received frames must not make the library read past the frame or write past the address list. */
static uint32_t rx_id;
static uint8_t rx_data[8];
static bool rx_pending;
static int failures;
static J1939 ecu;

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static void send_frame(uint32_t id, uint8_t dlc, uint8_t data[]) { (void)id; (void)dlc; (void)data; }
static void delay_ms(uint8_t milliseconds) { (void)milliseconds; }
static void read_frame(uint32_t *id, uint8_t data[], bool *is_new) {
    *is_new = rx_pending;
    if (rx_pending) {
        *id = rx_id;
        memcpy(data, rx_data, 8);
        rx_pending = false;
    }
}

static void inject(uint32_t id, const uint8_t data[8]) {
    rx_id = id;
    memcpy(rx_data, data, 8);
    rx_pending = true;
    Open_SAE_J1939_Listen_For_Messages(&ecu);
}

/* Broadcast (BAM) a multi packet message whose bytes are 1, 2, 3... */
static void inject_bam(uint32_t pgn, uint16_t size) {
    uint8_t packets = (uint8_t)((size + 6) / 7), p, j;
    const uint8_t cm[8] = {0x20, (uint8_t)size, (uint8_t)(size >> 8), packets, 0xFF,
        (uint8_t)pgn, (uint8_t)(pgn >> 8), (uint8_t)(pgn >> 16)};
    inject(0x1CECFF42, cm);
    for (p = 0; p < packets; p++) {
        uint8_t dt[8] = {(uint8_t)(p + 1)};
        for (j = 0; j < 7; j++) {
            dt[j + 1] = p * 7 + j < size ? (uint8_t)(p * 7 + j + 1) : 0xFF;
        }
        inject(0x1CEBFF42, dt);
    }
}

/* The first received bytes are 1, 2, 3... and the rest are 0 */
static bool holds(const uint8_t *data, unsigned int received, unsigned int size) {
    unsigned int i;
    for (i = 0; i < size; i++) {
        if (data[i] != (i < received ? i + 1 : 0)) {
            return false;
        }
    }
    return true;
}

static void claim(uint8_t address) {
    const uint8_t name[8] = {0};
    inject(0x18EEFF00 | address, name);
}

int main(void) {
    const uint8_t counting[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const uint8_t identification[8] = {'A', 'B', 'C', 'D', 0xFF, 0xFF, 0xFF, 0xFF};
    const uint8_t delete_5[8] = {5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    struct ECU_identification *e = &ecu.from_other_ecu_identifications.ecu_identification;
    struct Component_identification *c = &ecu.from_other_ecu_identifications.component_identification;
    struct Proprietary_A *a = &ecu.from_other_ecu_proprietary.proprietary_A;
    struct Proprietary_B *b = &ecu.from_other_ecu_proprietary.proprietary_B[0];
    int i, j;

    CAN_Set_Callback_Functions(send_frame, read_frame, NULL, delay_ms);
    CHECK(Open_SAE_J1939_Startup_ECU(&ecu));
    ecu.information_this_ECU.this_ECU_address = 0x80;
    b->pgn = 0xFF01;

    /* Single frames, with the default lengths */
    inject(0x18FDC542, identification);
    CHECK(e->length_of_each_field == 1);
    CHECK(e->ecu_part_number[0] == 'A' && e->ecu_serial_number[0] == 'B' && e->ecu_location[0] == 'C' && e->ecu_type[0] == 'D');
    inject(0x18FEEB42, identification);
    CHECK(c->length_of_each_field == 1);
    CHECK(c->component_product_date[0] == 'A' && c->component_model_name[0] == 'B' && c->component_serial_number[0] == 'C' && c->component_unit_name[0] == 'D');
    inject(0x14EF2342, counting);
    CHECK(holds(a->data, 8, sizeof(a->data)));
    inject(0x18FF0142, counting);
    CHECK(holds(b->data, 8, sizeof(b->data)));

    /* Full size multi packet messages still work after a single frame */
    inject_bam(0xFDC5, 120);
    CHECK(e->length_of_each_field == 30 && e->ecu_part_number[0] == 1 && e->ecu_type[29] == 120);
    inject_bam(0xFEEB, 120);
    CHECK(c->length_of_each_field == 30 && c->component_product_date[0] == 1 && c->component_unit_name[29] == 120);
    inject_bam(0xEF00, 15);
    CHECK(holds(a->data, 15, sizeof(a->data)));
    inject_bam(0xFF01, 60);
    CHECK(holds(b->data, 60, sizeof(b->data)));

    /* A multi packet message shorter than the configured size */
    inject_bam(0xEF00, 9);
    CHECK(holds(a->data, 9, sizeof(a->data)));

    /* A single frame after a long multi packet message */
    inject(0x18FDC542, identification);
    CHECK(e->length_of_each_field == 1 && e->ecu_type[0] == 'D');

    /* Fill the address list, delete and claim again: no duplicates and no wrap around */
    claim(0xFF);
    for (i = 0; i <= 253; i++) {
        claim((uint8_t)i);
    }
    CHECK(ecu.number_of_other_ECU == 255);
    inject(0x0002FF00, delete_5);
    CHECK(ecu.number_of_other_ECU == 254);
    claim(253);
    CHECK(ecu.number_of_other_ECU == 254);
    claim(5);
    CHECK(ecu.number_of_other_ECU == 255);
    for (i = 0; i < 255; i++) {
        for (j = i + 1; j < 255; j++) {
            CHECK(ecu.other_ECU_address[i] != ecu.other_ECU_address[j]);
        }
    }
    return failures != 0;
}
