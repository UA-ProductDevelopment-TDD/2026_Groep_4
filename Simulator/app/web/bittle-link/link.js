// Bittle Link: transport and OpenCat protocol for a Petoi Bittle, with no DOM or Studio dependencies.
// Transports: 'ble' (Nordic UART over Web Bluetooth), 'serial' (Web Serial, 115200 baud) and 'test' (logs only).
// Events: 'log' {kind, message}, 'note' {message} (what the user should see, such as how a stream kept time),
// 'state' {connected, transport, testMode, busy, developerMode, message}, 'rx' {text} (raw replies),
// 'joints' {angles: [16 servo angles]} whenever the robot reports its joint list (the j command),
// 'tx' {text, origin, binary, size} for every write that reached the robot (origin = the control that sent it).
// Console macros handled by press(): 'fp' read real positions once, 'fP' keep reading, '#on' switch the servos back on,
// '#random-on' / '#random-off' set the random behaviours, which the firmware only toggles.

const SERVICE = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const RX = '6e400002-b5a3-f393-e0a9-e50e24dcca9e';
const TX = '6e400003-b5a3-f393-e0a9-e50e24dcca9e';
const BLE_PACKET = 20;
let longWrites = null;   // CRAB: null = not tried yet, true / false = the robot does / does not take long writes
const STOPPED = 'Motion stopped.';
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

// Pack [servo, angle] pairs into as few "i servo angle ..." text commands as fit in one BLE packet each.
export function packJointCommands(entries, limit = BLE_PACKET - 1) {
  const commands = []; let current = 'i';
  for (const [servo, angle] of entries) {
    const pair = ` ${servo} ${Math.round(angle)}`;
    if (current !== 'i' && (current + pair).length > limit) { commands.push(current); current = 'i'; }
    current += pair;
  }
  if (current !== 'i') commands.push(current);
  return commands;
}

export function createLink() {
  const events = new EventTarget();
  let connected = false, mode = '', device, characteristic, notifications;
  let port, writer, reader, readTask, closing = false, busy = false, epoch = 0, message = '';
  let writeQueue = Promise.resolve(), uploadedSignature = '', developerMode = true;
  let battery = null, timingAt = 0;   // CRAB: last battery reading; when the gait timing was last set (ms)
  let rxLine = '', lastJoints = null;  // last joint list reported by the robot (servo degrees, index = servo number)
  // CRAB: knee servos 12-15 mounted flipped turn the other way. With kneeSign -1 every angle this link sends to (and
  // reads from) servos 12-15 is negated, so the real robot moves exactly like the simulator, whatever the firmware.
  let kneeSign = 1;
  const KNEES = new Set([12, 13, 14, 15]);
  // CRAB claw v3: the pincer servo (2) turns the moving finger through gears (16 : 20 teeth, the other way round):
  // servo = -1.25 x finger. The Studio thinks in finger angles (0 closed, negative open), the robot gets servo angles.
  const PINCER = 2, PINCER_GEAR = -1.25;
  // CRAB: the real robot's straight-down zero per servo (user-data/crab-config.json "servo_zero", sent by the server as
  // degrees per servo number, before the knee flip). Every angle this link sends gets its servo's zero added, and every
  // angle it reads back has it taken off again, so the Studio, the simulator and the trainer all think in true angles.
  let zero = {};
  const zeroOf = servo => Number(zero[Number(servo)]) || 0;
  // CRAB 20 Dec: optional gain per leg servo (crab-config.json "servo_gain", default 1.0 = off): sent angle = true angle
  // x gain + zero, the same for walks, postures and the Joints panel (all go through mapAngle / mapSkill below).
  let gain = {};
  const gainOf = servo => Number(gain[Number(servo)]) || 1;
  const mapAngle = (servo, angle) => KNEES.has(Number(servo)) ? Math.round(kneeSign * (angle * gainOf(servo) + zeroOf(servo))) : Number(servo) === PINCER ? Math.round(PINCER_GEAR * angle) : Math.round(angle * gainOf(servo) + zeroOf(servo));
  const unmapAngle = (servo, angle) => KNEES.has(Number(servo)) ? (kneeSign * angle - zeroOf(servo)) / gainOf(servo) : Number(servo) === PINCER ? angle / PINCER_GEAR : (angle - zeroOf(servo)) / gainOf(servo);
  function mapSkill(values) {             // an OpenCat skill array (K packet): negate the knee columns, gear the pincer
    const v = values.slice(), n = v[0];
    let head, width, knees, count, pincer = -1;
    if (n < 0) { head = 7; width = 20; knees = [12, 13, 14, 15]; count = -n; pincer = PINCER; }
    else if (n === 1 && v.length === 20) { head = 4; width = 16; knees = [12, 13, 14, 15]; count = 1; pincer = PINCER; }
    else if (v.length === 4 + 8 * n) { head = 4; width = 8; knees = [4, 5, 6, 7]; count = n; }
    else if (v.length === 4 + 12 * n) { head = 4; width = 12; knees = [8, 9, 10, 11]; count = n; }
    else return v;
    // angle ratio 2 (v[3]) halves the stored numbers: the pincer stays inside int8 either way (at most 62)
    const ratio = Number(v[3]) > 1 ? Number(v[3]) : 1, base = width === 8 ? 8 : width === 12 ? 4 : 0;
    for (let f = 0; f < count; f++) {
      for (let col = 0; col < width; col++) {   // straight-down zero first (in stored units: angle ratio 2 halves it)
        const z = zeroOf(base + col), g = gainOf(base + col);
        if ((z || g !== 1) && base + col !== PINCER) v[head + f * width + col] = Math.round(v[head + f * width + col] * g + z / ratio);
      }
      if (kneeSign !== 1) for (const k of knees) v[head + f * width + k] = -v[head + f * width + k];
      if (pincer >= 0) v[head + f * width + pincer] = Math.round(PINCER_GEAR * v[head + f * width + pincer]);
    }
    return v;
  }
  function mapText(value) {               // "i 12 45 13 30" / "m 12 45": negate knee angles, gear the pincer
    const m = /^([imM])((?:\s+-?\d+)+)\s*$/.exec(value);
    if (!m) return value;
    const n = m[2].trim().split(/\s+/).map(Number);
    for (let i = 0; i + 1 < n.length; i += 2) n[i + 1] = mapAngle(n[i], n[i + 1]);
    return `${m[1]} ${n.join(' ')}`;
  }
  function setZeroOffsets(map) {
    const next = {};
    for (const [servo, degrees] of Object.entries(map || {})) if (Number(degrees) && Number(servo) >= 8 && Number(servo) <= 15) next[Number(servo)] = Number(degrees);
    if (JSON.stringify(next) !== JSON.stringify(zero)) { zero = next; uploadedSignature = ''; }
  }
  const zeroOffsets = () => ({...zero});
  function setGains(map) {
    const next = {};
    for (const [servo, g] of Object.entries(map || {})) if (Number(g) >= 0.5 && Number(g) <= 1.5 && Number(g) !== 1 && Number(servo) >= 8 && Number(servo) <= 15) next[Number(servo)] = Number(g);
    if (JSON.stringify(next) !== JSON.stringify(gain)) { gain = next; uploadedSignature = ''; }
  }
  const gains = () => ({...gain});
  function setKneeSign(sign) { const next = sign < 0 ? -1 : 1; if (next !== kneeSign) { kneeSign = next; uploadedSignature = ''; } }
  let randomMind = null;  // whether the robot's random behaviours are on, as its last answer to z said (Z on, z off)
  // Custom skills play either streamed (frames sent as binary I packets, starts at once) or uploaded (one K packet).
  let playbackMode = 'stream', streamId = 0, lastStreamed = null;
  try { playbackMode = localStorage.getItem('bittle-playback') === 'upload' ? 'upload' : 'stream'; } catch {}

  const emit = (type, detail) => events.dispatchEvent(new CustomEvent(type, {detail}));
  const log = (kind, text) => emit('log', {kind, message: text});
  const note = text => { log('INFO', text); emit('note', {message: text}); };
  const status = () => ({connected, transport: mode, testMode: mode === 'test', busy, developerMode, message, battery});
  const setState = (text = '') => { message = text; emit('state', status()); };
  const guard = () => { if (!connected) throw new Error('Connect Bittle first.'); };

  function receivedText(text) {
    if (!text) return;
    emit('rx', {text}); log('RX', text.replace(/[\r\n]+/g, ' ').trim());
    // The j report ends with a line of 16 angles separated by ',<tab>' (tools.h list2String).
    rxLine = (rxLine + text).slice(-2000);
    const lines = rxLine.split(/\r?\n/); rxLine = lines.pop();
    for (const line of lines) {
      if (line.trim() === 'Z' || line.trim() === 'z') randomMind = line.trim() === 'Z';
      // CRAB: battery ('P' asks the firmware). A tired battery makes the servos weak: they stall, the board can reset
      // (beeps, a sudden dog pose, and gaits twice as fast because the reset forgets the slow gait timing).
      const volts = line.match(/Voltage:\s*([\d.]+)/);
      if (volts) {
        battery = Number(volts[1]); emit('battery', {volts: battery});
        log(battery < 7.2 ? 'ERROR' : 'INFO', battery < 7.2 ? `Battery ${battery.toFixed(2)} V: too low for walking, charge it (servos get weak and stall)` : `Battery ${battery.toFixed(2)} V`);
      }
      // the firmware starting up again (power dip): its gait timing and gyro reactions are back to Petoi's defaults
      if (/^\s*(\* ?Start|Ready!|Init|Bittle|Flush)/i.test(line) || /Calibrated|imu/i.test(line) && /init/i.test(line)) timingAt = 0;
      const values = line.split(',').map(v => v.trim()).filter(Boolean);
      if (values.length === 16 && values.every(v => /^-?\d+$/.test(v))) { lastJoints = values.map((v, i) => unmapAngle(i, Number(v))); emit('joints', {angles: lastJoints}); }
    }
  }
  function received(event) { receivedText(new TextDecoder().decode(event.target.value)); }
  function lost() {
    epoch++; connected = busy = false; log('INFO', 'Bluetooth connection lost'); setState('Connection lost');
    if (mode === 'ble' && device && !closing) reconnect(device);
  }
  // CRAB: the Bluetooth link drops now and then (a power dip when the servos start, the robot resetting, distance). The
  // robot chosen once can be reconnected without the device picker: try a few times before giving up, so a command sent
  // a moment later does not end in "GATT Server is disconnected".
  async function reconnect(dev) {
    for (let attempt = 1; attempt <= 5; attempt++) {
      await new Promise(resolve => setTimeout(resolve, 600 * attempt));
      if (device !== dev || closing || connected) return;
      try {
        setState(`Reconnecting · try ${attempt}`);
        const server = await dev.gatt.connect(); const service = await server.getPrimaryService(SERVICE);
        notifications?.removeEventListener('characteristicvaluechanged', received);
        characteristic = await service.getCharacteristic(RX); notifications = await service.getCharacteristic(TX);
        notifications.addEventListener('characteristicvaluechanged', received); await notifications.startNotifications();
        connected = true; uploadedSignature = ''; log('INFO', `BLE reconnected: ${dev.name || 'Bittle'}`); setState('Connected · ble');
        await slowGaits();
        return;
      } catch (error) { log('INFO', `Reconnect ${attempt} failed: ${error.message}`); }
    }
    setState('Connection lost · press Connect');
  }
  async function readSerial() {
    const decoder = new TextDecoder();
    try { while (reader) { const {value, done} = await reader.read(); if (done) break; receivedText(decoder.decode(value, {stream: true})); } }
    catch (error) { if (!closing) log('ERROR', error.message); }
  }
  async function cleanup() {
    if (device) { device.removeEventListener('gattserverdisconnected', lost); notifications?.removeEventListener('characteristicvaluechanged', received); if (device.gatt.connected) device.gatt.disconnect(); device = characteristic = notifications = null; }
    if (reader) { try { await reader.cancel(); } catch {} try { reader.releaseLock(); } catch {} reader = null; }
    if (readTask) { try { await readTask; } catch {} readTask = null; }
    if (writer) { try { writer.releaseLock(); } catch {} writer = null; }
    if (port) { try { await port.close(); } catch {} port = null; }
  }

  // Connection. The browser device/port picker needs a user gesture, so call connect() from a click handler.
  async function connect(transport = 'ble') {
    await cleanup(); uploadedSignature = ''; mode = transport;
    if (mode === 'test') { connected = true; log('TEST', 'Connection simulation started'); }
    else if (mode === 'serial') {
      if (!navigator.serial) throw new Error('Web Serial is unavailable. Use Chrome or Edge on http://127.0.0.1 or https.');
      port = await navigator.serial.requestPort(); await port.open({baudRate: 115200}); writer = port.writable.getWriter(); reader = port.readable.getReader(); connected = true; readTask = readSerial(); log('INFO', 'Serial connection opened');
    } else if (mode === 'ble') {
      if (!navigator.bluetooth) throw new Error('Web Bluetooth is unavailable. Use Chrome or Edge on http://127.0.0.1 or https.');
      device = await navigator.bluetooth.requestDevice({filters: [{services: [SERVICE]}, {namePrefix: 'Bittle'}, {namePrefix: 'Petoi'}], optionalServices: [SERVICE]});
      device.addEventListener('gattserverdisconnected', lost); const server = await device.gatt.connect(); const service = await server.getPrimaryService(SERVICE);
      characteristic = await service.getCharacteristic(RX); notifications = await service.getCharacteristic(TX); notifications.addEventListener('characteristicvaluechanged', received); await notifications.startNotifications(); connected = true; log('INFO', `BLE connected: ${device.name || 'Bittle'}`);
    } else throw new Error(`Unknown transport “${transport}”.`);
    setState(mode === 'test' ? 'Test mode · nothing is sent to hardware' : `Connected · ${mode}`);
    if (developerMode) await sendCommand('gb', 'Developer mode (on connect)');
    await slowGaits();
    if (mode !== 'test') await sendCommand('P', 'Battery');
  }
  async function disconnect() { epoch++; busy = false; uploadedSignature = ''; closing = true; try { await cleanup(); } finally { closing = false; connected = false; log('INFO', 'Disconnected'); setState('Not connected'); } }

  // Raw writes are queued so commands, poses and skill uploads never interleave.
  function writeBytes(bytes, description, origin = '', binary = false) {
    const task = writeQueue.then(async () => {
      guard();
      if (mode === 'test') { log('TEST', description); emit('tx', {text: description, origin, binary, size: bytes.length, bytes: Array.from(bytes)}); testReply(bytes); return; }
      if (characteristic) {
        // CRAB: a long skill (K upload) goes in ONE write when the robot allows it (Bluetooth long write): Petoi's
        // firmware then gets it in one piece. Sent in 20-byte pieces, a pause of more than 200 ms between two pieces
        // makes the firmware cut the skill off and read the rest as new commands: wild moves, beeps, dog poses.
        let whole = bytes.length > BLE_PACKET && bytes.length <= 512 && characteristic.properties.write && longWrites !== false;
        if (whole) {
          try { await characteristic.writeValueWithResponse(bytes); longWrites = true; }
          catch (error) { longWrites = false; whole = false; log('INFO', `Long Bluetooth write refused (${error.message}); sending in pieces`); }
        }
        if (!whole) {
          for (let offset = 0; offset < bytes.length; offset += BLE_PACKET) {
            const chunk = bytes.slice(offset, offset + BLE_PACKET);
            if (characteristic.properties.write) await characteristic.writeValueWithResponse(chunk); else await characteristic.writeValueWithoutResponse(chunk);
            if (bytes.length > BLE_PACKET) await sleep(3);
          }
        }
        // a skill takes the firmware a moment to store and start: anything sent meanwhile would overwrite it
        if (bytes[0] === 75) await sleep(Math.min(700, 250 + bytes.length));   // 'K'
      } else {
        await writer.write(bytes);
        if (bytes[0] === 75) await sleep(Math.min(700, 250 + bytes.length));
      }
      log('TX', description);
      emit('tx', {text: description, origin, binary, size: bytes.length});
    });
    writeQueue = task.catch(() => {}); return task;
  }
  // Test mode answers j like the firmware (=, servo numbers, 16 angles), using the angles it was sent with i/m.
  const testAngles = new Array(16).fill(0);
  let testRandom = true;  // OpenCat starts with its random behaviours on
  function testReply(bytes) {
    const text = new TextDecoder().decode(bytes).trim();
    const joints = text.match(/^[im]\s*(-?\d+(?:\s+-?\d+)*)$/);
    if (joints) { const v = joints[1].split(/\s+/).map(Number); for (let i = 0; i + 1 < v.length; i += 2) if (v[i] >= 0 && v[i] < 16) testAngles[v[i]] = v[i + 1]; }
    if (text === 'z') { testRandom = !testRandom; setTimeout(() => receivedText(testRandom ? 'Z\r\n' : 'z\r\n'), 30); }
    if (text === 'j') setTimeout(() => receivedText(`=\r\n${[...Array(16).keys()].join('\t')}\t\r\n${testAngles.join(',\t')},\t\r\n`), 30);
  }
  function sendCommand(command, origin = '') {
    const value = mapText(String(command).trim());
    if (!value || value.length > 64 || /[^\x20-\x7e]/.test(value)) throw new Error('Enter a printable Petoi command up to 64 characters.');
    const bytes = new TextEncoder().encode(value + '\n');
    if (characteristic && bytes.length > BLE_PACKET) throw new Error('BLE text commands may contain at most 19 characters.');
    return writeBytes(bytes, value, origin);
  }
  function sendPose(values, origin = '') {
    if (!Array.isArray(values) || !values.length || values.length % 2) throw new Error('Invalid servo pose.');
    const packet = new Uint8Array(values.length + 2); packet[0] = 'I'.charCodeAt(0);
    values = values.map((value, index) => index % 2 ? mapAngle(values[index - 1], value) : value);
    values.forEach((value, index) => { if (!Number.isInteger(value) || value < -128 || value > 127) throw new Error('Servo values must fit signed bytes.'); packet[index + 1] = value & 255; });
    packet[packet.length - 1] = '~'.charCodeAt(0);
    if (characteristic && packet.length > BLE_PACKET) throw new Error('A BLE pose packet may contain at most 9 joints.');
    return writeBytes(packet, `I · ${values.length / 2} joints`, origin, true);
  }
  function uploadSkill(values, description, origin = description) {
    values = mapSkill(values);
    const packet = new Uint8Array(values.length + 2); packet[0] = 'K'.charCodeAt(0);
    values.forEach((value, index) => packet[index + 1] = value & 255); packet[packet.length - 1] = '~'.charCodeAt(0);
    return writeBytes(packet, `K upload · ${description} · ${packet.length} bytes`, origin, true);
  }

  // Streaming: decode the skill's frames (16 servo angles each, as in the K packet built by motion_export.py) and send
  // the walking servos of every frame as one binary I packet on a fixed time grid. Gaits loop until another command.
  const STREAM_SERVOS = [0, 8, 9, 10, 11, 12, 13, 14, 15];  // head + 8 legs: 9 pairs fill one 20-byte BLE packet
  function skillFrames(skill) {
    if (skill[0] === 1) return [skill.slice(4, 20)];
    const frames = [];
    for (let i = 0; i < -skill[0]; i++) frames.push(skill.slice(7 + i * 20, 7 + i * 20 + 16));
    return frames;
  }
  function cancelStream() { streamId++; }
  function streamSkill(entry, name, origin) {
    const frames = skillFrames(entry.skill), hz = Math.max(1, Math.min(50, Number(entry.hz) || 20));
    const id = ++streamId, token = epoch, interval = 1000 / hz, live = () => id === streamId && token === epoch && connected;
    lastStreamed = {entry, name};
    log('INFO', `${name} streamed: ${frames.length} frame${frames.length === 1 ? '' : 's'} at ${hz} Hz${entry.type === 'gait' ? ', looping' : ''}`);
    // Real time, as the simulator plays it: each send is the frame due now, and the frames a slow link could not carry
    // in time are skipped rather than queued, so the robot never falls behind; a motion ends on its last frame.
    const send = frame => sendPose(STREAM_SERVOS.flatMap(servo => [servo, frame[servo]]), origin);
    const loop = entry.type === 'gait', start = performance.now();
    let sent = 0, next = 0, skipped = 0;
    const report = () => {
      const seconds = (performance.now() - start) / 1000, carried = seconds > 0 ? sent / seconds : hz;
      if (!skipped) return note(`${name}: ${sent} frames at ${hz} Hz, on time`);
      note(`${name}: asked ${hz} Hz, the link carried ${carried.toFixed(0)} Hz; ${skipped} of ${skipped + sent} frames skipped to stay on time. `
        + 'Lower the function\'s Hz, or use USB, to send every frame.');
    };
    const run = async () => {
      while (live()) {
        // Always through a timer, even when late, so that Stop and everything else still get their turn.
        await sleep(Math.max(0, start + next * interval - performance.now()));
        if (!live()) break;
        // The frame for now: those whose time passed while the last one was being sent are skipped.
        const now = Math.max(next, Math.floor((performance.now() - start) / interval));
        if (!loop && now >= frames.length) {
          if (next < frames.length) { skipped += frames.length - 1 - next; await send(frames[frames.length - 1]); sent++; }
          break;
        }
        skipped += now - next;
        await send(frames[now % frames.length]); sent++;
        next = now + 1;
      }
      report();
    };
    return run().catch(error => log('ERROR', error.message));
  }

  // Firmware skills: {skill: int[], signature, type, hz}. In upload mode the last uploaded skill lives in the firmware's
  // T slot, so an unchanged skill is recalled with a single 'T' instead of a full upload.
  async function sendSkill(entry, name = 'Custom skill', origin = name) {
    guard();
    if (playbackMode === 'stream') { streamSkill(entry, name, origin); return; }
    if (entry.type === 'gait') await gaitTiming(entry);
    const {skill, signature} = entry;
    if (signature && uploadedSignature === signature) { await sendCommand('T', origin); log('INFO', `${name} recalled instantly with T`); }
    else { await uploadSkill(skill, name, origin); uploadedSignature = signature || ''; log('INFO', `${name} stored as the firmware's T skill`); }
  }
  async function runSkill(entry, name) {
    busy = true; setState(`Starting ${name}…`);
    try { await sendSkill(entry, name); busy = entry.type === 'gait'; setState(busy ? `${name} running in firmware · press Stop` : `${name} started in firmware`); }
    catch (error) { busy = false; setState(); throw error; }
  }

  // Cancellation: every new action bumps the epoch; long-running loops abort when their token is stale.
  function wait(ms, token) { return new Promise((resolve, reject) => { const started = performance.now(); const tick = () => { if (!connected || token !== epoch) return reject(new Error(STOPPED)); if (performance.now() - started >= ms) return resolve(); setTimeout(tick, Math.min(20, ms)); }; tick(); }); }
  // Servo feedback is printed to USB only, but it also updates the joint list that j reports on every port.
  // Plain f (not fp) marks a measurement as running, so the firmware re-attaches the servos (which reading detaches)
  // on the next command: here the j that reports the result (OpenCatEsp32 reaction.h / espServo.h).
  async function readPositions(token, origin = 'Read positions') { await sendCommand('f', origin); await wait(350, token); await sendCommand('j', origin); }
  async function livePositions(token) {
    try { while (token === epoch && connected) { await readPositions(token, 'Live positions'); await wait(250, token); } }
    catch (error) { if (error.message !== STOPPED) log('ERROR', error.message); }
  }
  async function motorsOn(origin = 'Motors on') {
    // The firmware has no 'servos on' command: ':' restores full servo stiffness (reading leaves them soft), and
    // commanding the last read positions powers them on where the legs are.
    await sendCommand(':', origin);
    if (!lastJoints) { log('INFO', 'No positions read yet: motors on via kbalance'); return sendCommand('kbalance', origin); }
    const pairs = [0, 8, 9, 10, 11, 12, 13, 14, 15].map(servo => [servo, lastJoints[servo]]);
    for (const command of packJointCommands(pairs)) await sendCommand(command, origin);
    log('INFO', 'Motors on, holding the last read positions');
  }
  async function setRandom(on, token, origin) {
    // OpenCat has no 'on' or 'off' for its random behaviours, only z, which toggles them and answers Z when they are now
    // on, z when off: send z, and once more when the answer is the other way.
    for (let attempt = 0; attempt < 2; attempt++) {
      randomMind = null;
      await sendCommand('z', origin);
      const started = performance.now();
      while (randomMind === null && performance.now() - started < 1000) await wait(20, token);
      if (randomMind === null) { note('No answer to z: this firmware may have no random behaviours (RANDOM_MIND)'); return; }
      if (randomMind === on) { log('INFO', on ? 'Random behaviours on' : 'Random behaviours off'); return; }
    }
  }
  async function press(command, origin = '') {
    guard(); epoch++; busy = false;
    const token = epoch;
    if (command === 'fp') { await readPositions(token, origin || 'Read positions').catch(error => { if (error.message !== STOPPED) throw error; }); setState(); return; }
    if (command === 'fP') { livePositions(token); setState('Reading positions live · press any command to stop'); return; }
    if (command === '#on') { await motorsOn(origin || 'Motors on'); setState(); return; }
    if (command === '#random-on' || command === '#random-off') {
      await setRandom(command === '#random-on', token, origin || 'Random behaviours').catch(error => { if (error.message !== STOPPED) throw error; });
      setState(); return;
    }
    // In stream mode nothing was uploaded, so 'play last skill' streams the last custom skill again.
    if (command === 'T' && playbackMode === 'stream' && lastStreamed) { streamSkill(lastStreamed.entry, lastStreamed.name, origin || 'Play last skill'); setState(); return; }
    await sendCommand(command, origin);
    // gb/gB are developer mode's own commands, so keep its state truthful when they are sent directly.
    if (command === 'gb' || command === 'gB') { developerMode = command === 'gb'; log('INFO', developerMode ? 'Gyro off · developer mode on' : 'Gyro on · developer mode off'); }
    setState();
  }
  // CRAB: play a skill array on the robot from its own memory (K upload; an unchanged skill is recalled with T).
  // Crab Studio uses this for the crab commands, so the robot plays the crab skill even when its firmware still has
  // the dog's skill table. Gaits keep looping on the robot until the next command.
  async function playFirmware(entry, name, origin = name) {
    guard(); epoch++; cancelStream(); busy = false;
    const {skill, signature} = entry;
    if (entry.type === 'gait') await gaitTiming(entry);
    if (signature && uploadedSignature === signature) await sendCommand('T', origin);
    else { await uploadSkill(skill, name, origin); uploadedSignature = signature || ''; }
    busy = entry.type === 'gait';
    setState(busy ? `${name} running on the robot · press Stop` : `${name} sent to the robot`);
  }
  async function stopWith(entry) {
    epoch++; cancelStream(); busy = false; setState('Stopping…');
    if (connected) await playFirmware(entry, entry.name || 'Stop', 'Stop');
    setState(connected ? 'Connected · motion stopped' : 'Not connected');
  }
  async function stop() { epoch++; const active = busy; busy = false; setState('Stopping…'); if (connected) await sendCommand('kbalance', 'Stop'); setState(connected ? 'Connected · motion stopped' : 'Not connected'); if (active) log('INFO', 'Motion stopped; balance pose requested'); }
  async function setDeveloperMode(enabled) { if (busy) await stop(); developerMode = !!enabled; if (connected) { await sendCommand(enabled ? 'gb' : 'gB', 'Developer mode'); await slowGaits(); } log('INFO', enabled ? 'Developer mode enabled' : 'Developer mode disabled'); setState(); }
  // CRAB: Petoi's firmware plays a gait frame every 3 + runDelay ms. ',' adds 1 ms up to its maximum, 20 (a 'g...'
  // command sets it back to 8). 30 x ',' (spaced, so the firmware reads each one) always ends at 20: one frame takes
  // 24 ms, as in Crab Studio's simulator.
  async function slowGaits() {
    if (mode === 'test') return;
    for (let i = 0; i < 30; i++) { await sendCommand(',', 'Gait timing (runDelay 20)'); await sleep(60); }
    timingAt = performance.now(); frameMs = 24;
    log('INFO', 'Gait timing set: one frame per 24 ms');
  }
  // CRAB: before every gait, make sure the firmware still plays it at 24 ms per frame with its dog reactions off.
  // A power dip resets the board: it then plays gaits at 11 ms per frame (twice as fast) and answers every bump with a
  // dog move (wkL, rc, 'lifted'...). gb turns the reactions off (and sets runDelay to 8), 12 x ',' brings it to 20.
  // Done again when the last time is more than 4 s ago (a quick series of gaits, like the sweep, is not slowed).
  // CRAB: a v2 walk may carry frame_ms (e.g. 48): then ',<frame_ms - 3>' sets the firmware's runDelay exactly. Only the
  // crab firmware with ',N' (reaction.h, 18 Dec) understands that; Petoi's reads it as one ',' (+1 ms). Walks without
  // frame_ms keep the 24 ms timing as before.
  let frameMs = 24;
  async function gaitTiming(entry = {}) {
    const wanted = Number(entry.frame_ms) || 24;
    if (mode === 'test' || (performance.now() - timingAt < 4000 && wanted === frameMs)) return;
    await sendCommand('gb', 'Gait timing: gyro reactions off');
    if (wanted !== 24) { await sendCommand(`,${wanted - 3}`, `Gait timing (${wanted} ms per frame)`); await sleep(60); }
    else for (let i = 0; i < 12; i++) { await sendCommand(',', 'Gait timing (runDelay 20)'); await sleep(40); }
    frameMs = wanted;
    timingAt = performance.now();
  }

  // CRAB: straight-down zero. entries: [servo, angle] = what the Studio sends (before the knee negation) while the
  // real legs stand straight down. The firmware keeps a zero offset per servo (its calibration, stored on the robot)
  // and adds it to every angle it plays, from the Studio, from its own skills and gaits. 'c<servo> 1008' adds 8 degrees
  // to that offset, 'c<servo> -1006' takes 6 off (Petoi's incremental calibration); 's' saves them. Afterwards angle 0
  // is straight down on the robot, as in the simulator. Returns the offsets added [[servo, degrees]] (for undo).
  async function addZeroOffsets(entries, origin = 'Straight-down zero') {
    guard();
    if (Object.keys(zero).length) throw new Error('The Studio already adds your straight-down zero to every angle (servo_zero in user-data/crab-config.json). Saving it on the robot as well would correct twice: set "servo_zero_enabled": false first.');
    if (mode === 'test') log('TEST', 'Zero offsets are only logged in test mode');
    const added = [];
    for (const [servo, angle] of entries) {
      const degrees = Math.round(mapAngle(servo, angle));
      if (!degrees) continue;
      if (Math.abs(degrees) > 30) throw new Error(`Servo ${servo}: ${degrees} degrees is too far for a zero correction (at most 30). Set the legs straight down first.`);
      added.push([Number(servo), degrees]);
    }
    if (!added.length) { log('INFO', 'Zero: nothing to change'); return added; }
    for (const [servo, degrees] of added) {
      await sendCommand(`c${servo} ${degrees > 0 ? 1000 + degrees : -1000 + degrees}`, origin);
      await sleep(150);
    }
    await sendCommand('s', origin); await sleep(300);
    timingAt = 0;      // leaving calibration turns the firmware's gyro reactions back on: set them off before a gait
    log('INFO', `Zero offsets saved on the robot: ${added.map(([servo, d]) => `servo ${servo} ${d > 0 ? '+' : ''}${d}`).join(', ')}`);
    return added;
  }

  // Composed buttons: {name, repeat, steps: [{kind: 'command', command, wait_ms} | {kind: 'motion', motion_id, wait_ms}]}.
  // resolveMotion(motion_id) must return a firmware skill entry {skill, signature, type, hz, name}.
  async function runSequence(item, {resolveMotion, onStep} = {}) {
    guard();
    const token = ++epoch; busy = false; setState(`Running ${item.name}`); log('INFO', `Composed skill “${item.name}” started`);
    try {
      do {
        for (const [index, step] of item.steps.entries()) {
          if (token !== epoch || !connected) throw new Error(STOPPED);
          onStep?.(index);
          if (step.kind === 'command') { cancelStream(); await sendCommand(step.command, `${item.name} · step ${index + 1}`); }
          else {
            if (!resolveMotion) throw new Error('This console cannot run Studio functions.');
            const entry = await resolveMotion(step.motion_id);
            if (token !== epoch) throw new Error(STOPPED);
            await sendSkill(entry, entry.name || 'Studio function');
          }
          if (step.wait_ms) await wait(step.wait_ms, token);
        }
      } while (item.repeat && token === epoch && connected);
      log('INFO', `Composed skill “${item.name}” finished`);
    } catch (error) { if (error.message !== STOPPED) throw error; log('INFO', `Composed skill “${item.name}” interrupted`); }
    finally { onStep?.(-1); if (token === epoch) setState(connected ? 'Connected · ready' : 'Not connected'); }
  }

  Object.assign(events, {
    status, connect, disconnect, cleanup, sendCommand, sendPose, uploadSkill, sendSkill, runSkill,
    press, stop, stopWith, playFirmware, setKneeSign, setZeroOffsets, zeroOffsets, setGains, gains, setDeveloperMode, runSequence, addZeroOffsets,
    markBusy(value, text) { busy = !!value; setState(text); },
    cancelStream,
  });
  const setPlaybackMode = mode => { playbackMode = mode === 'upload' ? 'upload' : 'stream'; try { localStorage.setItem('bittle-playback', playbackMode); } catch {} log('INFO', `Custom skills will be ${playbackMode === 'stream' ? 'streamed frame by frame' : 'uploaded as one skill'}`); };
  // Live getters (Object.assign would copy their current values instead).
  return Object.defineProperties(events, {connected: {get: () => connected}, developerMode: {get: () => developerMode}, lastJoints: {get: () => lastJoints},
    playbackMode: {get: () => playbackMode, set: setPlaybackMode}});
}
