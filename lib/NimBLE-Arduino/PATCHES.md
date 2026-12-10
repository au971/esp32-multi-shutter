# Local patches on top of NimBLE-Arduino 2.6.0

1. `src/nimble/porting/npl/freertos/src/npl_os_freertos.c`
   `na_npl_freertos_mempool_init()`: keep the NPL pools that the ESP32-C6/H2
   controller already initialised. Re-initialising them with hard-coded counts
   shrank the callout pool to 8 and crashed (`npl_freertos_callout_init`
   assertion) when the 4th phone connected.

2. `src/NimBLEDevice.cpp`
   On ESP32-C6/H2/C5/C2, set `bt_cfg.ble_ll_resolv_list_size = 16`.
   The controller allocates the resolving list from this value; the default of 4
   cannot hold the IRKs of 8 privacy-enabled phones, so some could not
   reconnect after a reboot (`failed to configure restored IRK`).

Everything else is upstream 2.6.0.
