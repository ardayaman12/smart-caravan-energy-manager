# Smart Caravan: Dynamic Energy and Load Management

A FreeRTOS-based energy manager for off-grid systems such as caravans and solar setups. Instead of cutting all power when the battery gets low, it **sheds loads step by step according to a user-defined priority order**, so critical devices like the fridge stay powered the longest and the battery is protected from deep discharge.

Developed as a course project for **EEE 4236 Embedded Systems** (Manisa Celal Bayar University) on a **Deneyap Kart v1 (ESP32-WROVER-E)**.

![Web control panel](docs/web_panel.png)
*Web control panel served by the board at 192.168.4.1. The potentiometer is at its minimum position (0 % battery), so the system is in critical mode and all outlets are shed.*

## The idea

Classic systems switch everything off at once when the battery is critical. Here, each outlet has a priority (1 = critical, 2 = medium, 3 = low) that the user can change from a phone. As the battery level drops, low-priority outlets are switched off first, and critical ones last. What is plugged into an outlet is up to the user: a fridge can sit on outlet 1 or outlet 2, and its importance is set by the priority given to that outlet.

## Prototype setup

This is a bench prototype built to be demonstrated live. The battery and the outlets are simulated:

| Real system | Prototype |
|---|---|
| Battery voltage / current sensor | **B10K potentiometer** on `A0` (3.3 V), mapped to 0-100 % state of charge and 10.5-14.4 V |
| 3 relay-switched outlets | **3 LEDs** with 330 Ohm resistors on `D12`, `D13`, `D14`. Each LED stands for one outlet, not for a specific appliance |

| Outlet | LED | Pin | Default device label | Default priority |
|---|---|---|---|---|
| 1 | Red | D12 | Fridge | 1 (critical) |
| 2 | Blue | D13 | TV | 2 (medium) |
| 3 | Green | D14 | Lighting | 3 (low) |

The device names are only labels. In the web panel the user renames the device on any outlet and assigns its priority; the load-shedding logic works on the outlet's priority, not on the type of appliance.

## Software architecture

The firmware is a single `.ino` file (about 1,800 lines including the embedded web page), written with the ESP32 Arduino core only (`WiFi.h`, `WebServer.h`, FreeRTOS). No third-party libraries.

Two FreeRTOS tasks run on separate cores, so slow network work can never delay the protection logic:

| Task | Core | Priority | Job |
|---|---|---|---|
| `TaskControl` | 1 | 2 | Reads the ADC every **50 ms** (`vTaskDelayUntil`, fixed period), applies a **15-sample moving average**, computes SoC and voltage, runs the hysteresis load-shedding logic and drives the outputs |
| `TaskNetwork` | 0 | 1 | Runs a Wi-Fi access point and the web server |

- **Shared state with a mutex.** Both tasks share one state structure protected by a FreeRTOS mutex. The control task keeps running and protecting the battery even if no phone is connected.
- **Hysteresis.** A 3 % band keeps outlets from flickering around a threshold:

| Priority | Switch off below | Switch back on above |
|---|---|---|
| 3 (low) | 50 % | 53 % |
| 2 (medium) | 25 % | 28 % |
| 1 (critical) | 10 % | 13 % |

- **System modes:** Normal (50 % and above), Saving (25-50 %), Critical (below 25 %).
- **Response time:** the control loop runs every 50 ms.

## Web panel

The board creates its own Wi-Fi network, no internet needed:

1. Connect to the network `Akilli_Karavan`.
2. Open `http://192.168.4.1` in a browser.

From the dark-theme, mobile-friendly panel you can:

- watch battery percentage, voltage, filtered ADC value and system mode live,
- rename the device on each outlet and change its priority (1-2-3) with one tap,
- see the outlet states and a timestamped event log with alerts when outlets are shed or restored.

## Build and run

1. Install the ESP32 / Deneyap board support in the Arduino IDE.
2. Open `AkilliKaravan/AkilliKaravan.ino`, select **Deneyap Kart**, and upload.
3. Wire the potentiometer to `A0` and the LEDs to `D12`, `D13`, `D14` as in the table above.
4. Open the Serial Monitor at the baud rate set in the sketch for debug output once per second.

> The access point password is a demo value (`12345678`) set in the sketch. Change `AP_PASS` before using it anywhere real.

## Limitations and next steps

- The potentiometer maps linearly from 10.5 V to 14.4 V. A real lead-acid or LiFePO4 battery has a non-linear voltage-to-charge curve and its voltage sags under load, so a real build needs a proper SoC estimate (for example current integration plus voltage correction).
- A real system needs a voltage divider or sensor module for the battery, an isolated current sensor, relays or MOSFETs rated for the loads, and fuses.
- The event log lives in the browser and is not stored on the board.

## Author

**Hasan Arda Yaman**, Electrical-Electronics Engineering student at Manisa Celal Bayar University.
[GitHub](https://github.com/ardayaman12) · [LinkedIn](https://linkedin.com/in/hasan-arda-yaman-739910333)
