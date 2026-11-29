# SVM-PLC Custom Firmware Skill

Use this skill with any AI coding assistant to turn a user's machine description into a private SVM-PLC firmware project. The base firmware starts on Module View and has no machine-specific GUI. A custom GUI can replace that startup view while retaining access to the boilerplate tabs: Module View, Graph, Channel Config, Terminal, Simulator, Calibration, WLAN Setup, Firmware Update, and API Help.

## Operating procedure for the AI

The user may provide only a description of the machine. Take responsibility for repository setup, code changes, cloud build, and reporting the result, provided the AI environment has file-editing, terminal, and authenticated GitHub access.

1. **Clarify behavior before coding.** Identify the required sensor and output module/channel, signal polarity, start/stop conditions, time limits, and safe state on sensor fault, PLC disconnect, reboot, or power loss. Ask the user about missing or ambiguous physical I/O details; never invent channel assignments or assume an output's safe state.
2. **Create or use a private or public repository.** The source is `https://github.com/SVMtec/SVM-PLC.git`, branch `main`. If the user already has a project repository, use it. Otherwise create a new repository from that branch, then push the working copy there. Never push machine-specific code to the public source repository, make a repository public, force-push, or overwrite an unrelated repository.
3. **Check access without exposing credentials.** Use an already-authorized GitHub integration or Git credentials. Never ask the user to paste a password, personal access token, or secret into chat. If repository creation, pushing, or Actions access is unavailable, explain the missing permission and provide the smallest manual step needed; do not claim it was done.
4. **Implement and review.** Put autonomous machine behavior in firmware code under `src/`, coordinating PLC I/O with the existing serial command and polling logic. Put presentation and operator interaction in `data/js/customMachineGui.js`. Keep the standard tabs available. Prefer non-blocking state machines and explicit fault handling; do not put safety-critical behavior in browser timers.
5. **Commit and trigger the build.** Review the diff for unrelated files and secrets, commit the intended changes, and push to the user's repository. A push starts `.github/workflows/build.yml`; if it does not, manually dispatch the `SVM-PLC Build` workflow.
6. **Check the actual build result.** Wait for the GitHub Actions run to complete and inspect its logs. If it fails, diagnose and fix the issue, then push and re-run. Make no more than three repair attempts before reporting the blocker and asking the user for help or missing information.
7. **Only after a successful run, prompt the user to install the images.** Provide the Actions run or artifact link and tell the user to download and extract the `SVM-PLC-<commit>` artifact. For a blank device or a device still using the old partition table, explain that the new table must be flashed once over USB using `bootloader.bin`, `partitions.bin`, `firmware.bin`, and `littlefs.bin` at the offsets documented in `README.md`; the web updater cannot change partitions. For a pre-flashed device with the V2 layout, ask them to upload `firmware.bin` and `littlefs.bin` in the device's Firmware Update tab and reboot only after successful uploads. Do not claim the device was updated.

**OTA deployment is not part of this workflow.** Do not attempt to upload firmware directly to a device or expose its update interface to the internet. The workflow only builds downloadable artifacts; device installation remains a user action.

If the AI environment cannot access GitHub Actions artifacts, give the user the Actions run link and artifact name so they can download the files themselves. If no authenticated GitHub access is available, the user must authorize an integration or perform the repository/push step described in `README.md`.

## Project map

- `src/main.cpp` contains the ESP32 firmware, PLC serial communication, network setup, HTTP API routes, and firmware/filesystem update handlers.
- `data/plc_control_esp32.html` is the browser UI served by the firmware. It contains the standard tabs, navigation, controller, and the optional custom GUI mount point.
- `data/js/customMachineGui.js` is the single optional machine-GUI entry point. It is not a plugin system: there is no discovery, upload, or registration mechanism.
- `data/js/adminAuth.js` handles the browser-side administrator login for Calibration, Terminal, Simulator, and Firmware Update. This is not server-side API authentication.
- `data/channelList.txt` is the web filesystem's default channel map. `SPIFFS/channelList.txt` is a tracked copy used by the firmware project.
- `partitions.csv` defines the dual-OTA app slots and LittleFS size for the 4 MB flash.
- `src/PLC_Web_API_Documentation.md` describes the existing HTTP API.
- `platformio.ini` pins Espressif platform 8.0.0, defines the PlatformIO build target (`wt32-eth01`), custom partition table, and LittleFS filesystem.
- `version.txt` is the single source for the firmware and web interface version. `scripts/version.py` generates the firmware define and `data/version.json`.

## Adding a machine GUI

Edit `data/js/customMachineGui.js` and replace `window.customMachineGui = null` with an object implementing `mount(container, controller)`. The firmware shows a Machine GUI tab and opens it at startup only when `mount` is available. If there is no custom GUI, the standard Module View remains the startup page. Returning `false` from `mount` disables the custom tab.

Example:

```js
window.customMachineGui = {
    mount(container, controller) {
        container.innerHTML = `
            <section>
                <h1>My Machine</h1>
                <div id="machineStatus">Waiting for PLC data</div>
            </section>
        `;
        this.status = container.querySelector('#machineStatus');
    },

    onDataUpdate(modules, controller) {
        const moduleCount = modules.length;
        this.status.textContent = controller.isConnected
            ? `Connected - ${moduleCount} module(s)`
            : 'Waiting for PLC connection';
    }
};
```

`mount` runs once after the main controller is created and receives the GUI's container and the `PLCController` instance. `onDataUpdate(modules, controller)` is optional; it runs after module rendering, each successful PLC value update, and disconnection. Read values from `modules` or controller helpers such as `getModules()`, `getChannelValue(moduleId, channelNumber)`, and `getChannelValueByName(moduleId, channelName, channelType)`. The controller also exposes its existing output, logging, and connection methods; inspect their definitions before relying on them.

Keep the custom GUI self-contained in this fixed entry point. It may add machine-specific markup and behavior inside the supplied container, but should not remove or replace the surrounding navigation or the standard tab containers. Those tabs remain available so operators can still inspect modules, configure channels, calibrate, set up WLAN, and update firmware. Errors thrown by `mount` or `onDataUpdate` are reported in the browser console and application log.

## Development workflow

1. Read the relevant code and API documentation before changing the PLC protocol, module parsing, or endpoint behavior.
2. Keep PLC serial I/O coordinated with the existing polling and synchronization logic in `src/main.cpp`. Do not add a competing UART reader or issue blocking serial commands from an unrelated background task.
3. Add or modify HTTP endpoints alongside the existing routes in `src/main.cpp`; document externally visible request and response changes in `src/PLC_Web_API_Documentation.md`.
4. For web UI changes, update the corresponding page and its existing JavaScript behavior. Preserve the standard tabs unless the product requirements explicitly call for removing one.
5. Update `version.txt` for a release. Let the PlatformIO pre-script synchronize `data/version.json` and the firmware version define.
6. Build both firmware and filesystem images for the target:

   ```sh
   pio run -e wt32-eth01
   pio run -e wt32-eth01 --target buildfs
   ```

7. Test the firmware and filesystem together on the target device. The firmware and LittleFS image are uploaded separately; confirm that the web UI version and reported firmware version agree after deployment.

## Cloud builds and OTA deployment

The GitHub Actions workflow in `.github/workflows/build.yml` builds the firmware and LittleFS image on pushes, pull requests, or manual dispatch. Its artifact contains `bootloader.bin`, `partitions.bin`, `firmware.bin`, and `littlefs.bin`. Users should create a repository from this template or push their clone to their own GitHub repository; a local-only clone does not trigger a cloud build.

The workflow builds artifacts only; it does not deploy to a device. A board already using the V2 partition layout can receive firmware and filesystem images through the Firmware Update tab. Blank boards and boards using the V1 layout need the V2 table flashed over USB; the browser updater cannot change it. A GitHub-hosted runner generally cannot reach a device on a private LAN. Do not expose the device's update endpoints to the public internet: firmware update requests are not authenticated server-side, and ArduinoOTA currently uses a shared password embedded in firmware.

## Safe extension guidelines

- Reuse existing API response shapes, error handling, and configuration persistence patterns.
- Validate browser-provided data on the firmware before using it or storing it.
- Keep secrets and device-specific credentials out of source, logs, and version control.
- Avoid changing the established PLC command protocol unless the connected PLC firmware supports the change.
- Check the working tree before editing and avoid including generated build output or unrelated local files in a change.
