#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "src/cyw43.h"

static bool tcpip_link_up[2];

void cyw43_cb_tcpip_init(cyw43_t *self, int itf) {
    (void)self;
    tcpip_link_up[itf] = false;
}

void cyw43_cb_tcpip_deinit(cyw43_t *self, int itf) {
    (void)self;
    tcpip_link_up[itf] = false;
}

void cyw43_cb_tcpip_set_link_up(cyw43_t *self, int itf) {
    (void)self;
    tcpip_link_up[itf] = true;
}

void cyw43_cb_tcpip_set_link_down(cyw43_t *self, int itf) {
    (void)self;
    tcpip_link_up[itf] = false;
}

void cyw43_cb_process_ethernet(void *cb_data, int itf, size_t len, const uint8_t *buf) {
    (void)cb_data;
    (void)itf;
    (void)len;
    (void)buf;
}

static void emit_event(uint32_t event_type, uint32_t status, uint32_t reason, uint16_t flags, uint8_t interface) {
    cyw43_async_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.event_type = event_type;
    ev.status = status;
    ev.reason = reason;
    ev.flags = flags;
    ev.interface = interface;
    cyw43_cb_process_async_event(&cyw43_state, &ev);
}

static void complete_wpa2_join(void) {
    emit_event(CYW43_EV_AUTH, CYW43_STATUS_SUCCESS, 0, 0, CYW43_ITF_STA);
    emit_event(CYW43_EV_LINK, CYW43_STATUS_SUCCESS, 0, 1, CYW43_ITF_STA);
    emit_event(CYW43_EV_PSK_SUP, CYW43_SUP_KEYED, 0, 0, CYW43_ITF_STA);
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    cyw43_init(&cyw43_state);
    assert(!tcpip_link_up[CYW43_ITF_STA]);
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_DOWN);

    // Begin WPA2 join: link stays down until AUTH + LINK + PSK_SUP arrive.
    cyw43_state.wifi_join_state = 0x0001;
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_JOIN);

    complete_wpa2_join();
    assert(tcpip_link_up[CYW43_ITF_STA]);
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_JOIN);

    // Post-association PSK_SUP failure must bring the STA TCP/IP link down.
    emit_event(CYW43_EV_PSK_SUP, CYW43_SUP_TIMEOUT, 0, 0, CYW43_ITF_STA);
    assert(!tcpip_link_up[CYW43_ITF_STA]);
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_BADAUTH);

    // Recovery when a fresh authentication/link/key exchange succeeds.
    complete_wpa2_join();
    assert(tcpip_link_up[CYW43_ITF_STA]);

    // Peer-initiated DEAUTH_IND (reason != 2) must drop TCP/IP link and recover on rejoin.
    emit_event(CYW43_EV_DEAUTH_IND, CYW43_STATUS_SUCCESS, 16, 0, CYW43_ITF_STA);
    assert(!tcpip_link_up[CYW43_ITF_STA]);
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_JOIN);
    complete_wpa2_join();
    assert(tcpip_link_up[CYW43_ITF_STA]);

    // Peer-initiated DISASSOC_IND on STA must also drop TCP/IP link and recover on rejoin.
    emit_event(CYW43_EV_DISASSOC_IND, CYW43_STATUS_SUCCESS, 8, 0, CYW43_ITF_STA);
    assert(!tcpip_link_up[CYW43_ITF_STA]);
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_JOIN);
    complete_wpa2_join();
    assert(tcpip_link_up[CYW43_ITF_STA]);

    // SET_SSID failure must also drop the STA TCP/IP link.
    emit_event(CYW43_EV_SET_SSID, CYW43_STATUS_NO_NETWORKS, 0, 0, CYW43_ITF_STA);
    assert(!tcpip_link_up[CYW43_ITF_STA]);
    assert(cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_NONET);

    printf("PASS\n");
    return 0;
}
