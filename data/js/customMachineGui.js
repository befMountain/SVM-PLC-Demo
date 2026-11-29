// Pressure regulation operator display.
// Autonomous control runs in firmware; this screen is read-only.
window.customMachineGui = {
    mount(container) {
        container.innerHTML = '<section style="max-width:760px;margin:0 auto;padding:24px 16px;font-family:Arial,sans-serif;color:var(--text-color,#222)">' +
            '<h2 style="margin:0 0 18px">Druckregelung</h2>' +
            '<div id="pressure-plc-state" role="status" style="padding:10px 14px;border-radius:8px;background:#eee;margin-bottom:16px">PLC wird geprüft …</div>' +
            '<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:14px">' +
            '<div style="border:1px solid #ccc;border-radius:10px;padding:18px"><div style="font-size:14px;color:#666">Pressure 1</div><div id="pressure-value-1" style="font-size:30px;font-weight:700;margin-top:8px">— Pa</div></div>' +
            '<div style="border:1px solid #ccc;border-radius:10px;padding:18px"><div style="font-size:14px;color:#666">Pressure 2</div><div id="pressure-value-2" style="font-size:30px;font-weight:700;margin-top:8px">— Pa</div></div>' +
            '<div style="border:1px solid #ccc;border-radius:10px;padding:18px"><div style="font-size:14px;color:#666">Ventil · Controller DO5</div><div id="pressure-valve-state" style="font-size:25px;font-weight:700;margin-top:8px">—</div></div></div>' +
            '<p style="font-size:13px;color:#666;margin-top:18px">Automatik: EIN bei einem Druck über 100 Pa; AUS bei beiden Drücken unter 50 Pa. Im Bereich dazwischen bleibt der letzte Zustand erhalten. Sensorfehler oder PLC-Verbindungsverlust führen zu AUS.</p></section>';
        this.plcState = container.querySelector('#pressure-plc-state');
        this.pressure1 = container.querySelector('#pressure-value-1');
        this.pressure2 = container.querySelector('#pressure-value-2');
        this.valve = container.querySelector('#pressure-valve-state');
    },

    onDataUpdate(modules, controller) {
        const connected = !!controller.isConnected;
        this.plcState.textContent = connected ? 'PLC verbunden' : 'PLC nicht verbunden';
        this.plcState.style.background = connected ? '#e5f4e8' : '#fbe8e8';

        if (!connected) {
            this.pressure1.textContent = '— Pa';
            this.pressure2.textContent = '— Pa';
            this.valve.textContent = 'AUS / nicht verfügbar';
            this.valve.style.color = '#b42318';
            return;
        }

        const pressureModule = (modules || []).find(module =>
            String(module.name || '').toUpperCase().startsWith('AI2_P')
        );
        const pressure1 = pressureModule && pressureModule.channels.find(ch => ch.channel === 1);
        const pressure2 = pressureModule && pressureModule.channels.find(ch => ch.channel === 2);
        const controllerModule = (modules || []).find(module => module.id === 0);
        const valveChannel = controllerModule && controllerModule.channels.find(ch => ch.channel === 5);

        const formatPressure = channel => {
            if (!channel || channel.value === undefined || channel.value === null || String(channel.value).trim() === '') return 'Sensorfehler';
            const value = Number(channel.value);
            return Number.isFinite(value) ? value.toFixed(2) + ' Pa' : 'Sensorfehler';
        };

        this.pressure1.textContent = formatPressure(pressure1);
        this.pressure2.textContent = formatPressure(pressure2);

        const valveOn = valveChannel && String(valveChannel.value).trim() === '1';
        this.valve.textContent = valveChannel ? (valveOn ? 'EIN' : 'AUS') : 'Nicht verfügbar';
        this.valve.style.color = valveOn ? '#16803c' : '#b42318';
    }
};
