"use strict";

const byId = (id) => document.getElementById(id);
const encoder = new TextEncoder();
const decoder = new TextDecoder();
const TASK_LABELS = {
  LFR: "Follow line",
  RT: "Turn right",
  LT: "Turn left"
};

let port = null;
let reader = null;
let writer = null;
let commandQueue = Promise.resolve();
let connected = false;
let running = false;
let runPending = false;
let eepromBlankPending = false;
let settingsLoaded = false;
let sequenceLoaded = false;
let taskSequence = [];
let activeStep = null;
let receiveBuffer = "";

function setStatus(message) {
  byId("status").textContent = message;
}

function updateControls() {
  const locked = !connected || !settingsLoaded || running || runPending ||
    eepromBlankPending;
  for (const id of ["leftPwm", "rightPwm", "blackThreshold", "blackIsHigh", "applySettings"]) {
    byId(id).disabled = locked;
  }
  byId("refreshTasks").disabled = !connected || running || runPending ||
    eepromBlankPending;
  byId("runSequence").disabled = !connected || !sequenceLoaded ||
    taskSequence.length === 0 || running || runPending || eepromBlankPending;
  byId("stopRun").disabled = !connected || (!running && !runPending);
  byId("blankEeprom").disabled = !connected || running || runPending ||
    eepromBlankPending;
}

function setConnection(message, isConnected) {
  const element = byId("connection");
  element.textContent = message;
  element.classList.toggle("connected", isConnected);
  byId("connectButton").textContent = isConnected ? "Disconnect" : "Connect USB";
  updateControls();
}

function sendCommand(command) {
  if (!writer) return Promise.reject(new Error("Connect to the Arduino first."));
  const activeWriter = writer;
  const write = commandQueue.then(() =>
    activeWriter.write(encoder.encode(`${command}\n`))
  );
  commandQueue = write.catch((error) => {
    setStatus(`Serial write failed: ${error.message}`);
  });
  return write;
}

function renderTaskSequence() {
  const flow = byId("taskFlow");
  flow.replaceChildren();

  if (!sequenceLoaded) {
    const empty = document.createElement("div");
    empty.className = "flowchart-empty";
    empty.textContent = "Connect to the robot to read its compiled route.";
    flow.append(empty);
    byId("taskSequenceStatus").textContent =
      "The robot has not reported its task array yet.";
    byId("taskSequenceStatus").className = "warning";
    updateControls();
    return;
  }

  if (taskSequence.length === 0) {
    const empty = document.createElement("div");
    empty.className = "flowchart-empty";
    empty.textContent = "The firmware reported an empty task array.";
    flow.append(empty);
    byId("taskSequenceStatus").textContent =
      "Add tasks to task[] and matching values to val[] in TaskSequence.h, then upload the firmware.";
    byId("taskSequenceStatus").className = "warning";
    updateControls();
    return;
  }

  taskSequence.forEach((item, index) => {
    const node = document.createElement("article");
    node.className = "flow-node";
    node.dataset.index = String(index);

    const number = document.createElement("span");
    number.className = "flow-node-number";
    number.textContent = String(index + 1);

    const code = document.createElement("span");
    code.className = "task-code";
    code.textContent = item.code;

    const content = document.createElement("div");
    const title = document.createElement("h3");
    title.textContent = TASK_LABELS[item.code];
    const description = document.createElement("p");
    description.textContent = item.code === "LFR"
      ? `Continue until ${item.value} junction${item.value === 1 ? "" : "s"}`
      : `Turn ${item.code === "RT" ? "right" : "left"} ${item.value}° using MPU6050`;
    content.append(title, description);
    node.append(number, code, content);

    if (activeStep === index) {
      node.classList.add("active");
      node.setAttribute("aria-current", "step");
    }
    flow.append(node);

    if (index < taskSequence.length - 1) {
      const connector = document.createElement("div");
      connector.className = "flow-connector";
      connector.setAttribute("aria-hidden", "true");
      flow.append(connector);
    }
  });

  byId("taskSequenceStatus").textContent =
    `Firmware route confirmed: ${taskSequence.length} task${taskSequence.length === 1 ? "" : "s"}. The robot stops after the last task.`;
  byId("taskSequenceStatus").className = "success";
  updateControls();
}

function updateActiveTask() {
  for (const node of byId("taskFlow").querySelectorAll(".flow-node")) {
    const active = Number(node.dataset.index) === activeStep;
    node.classList.toggle("active", active);
    if (active) node.setAttribute("aria-current", "step");
    else node.removeAttribute("aria-current");
  }
}

function handleTelemetry(fields) {
  if (fields.length < 16) return;
  byId("junctionCount").textContent = fields[1];
  byId("junctionSensor").textContent = fields[15] === "1" ? "DETECTED" : "CLEAR";
  running = fields[2] === "1";
  activeStep = running ? Number(fields[11]) - 1 : null;
  byId("runState").textContent = running ? "RUNNING" : "STOPPED";
  byId("leftOutput").textContent = fields[3];
  byId("rightOutput").textContent = fields[4];
  byId("stepState").textContent = `${fields[11]} / ${fields[12]}`;
  byId("yaw").textContent = `${fields[13]}°`;
  byId("imuState").textContent = fields[14] === "1" ? "READY" : "UNAVAILABLE";
  updateActiveTask();

  if (!settingsLoaded) {
    byId("leftPwm").value = fields[7];
    byId("rightPwm").value = fields[8];
    byId("blackThreshold").value = fields[9];
    byId("blackIsHigh").value = fields[10];
    settingsLoaded = true;
  }
  setConnection("Connected · 115200 baud", true);
}

function handleTaskSequence(fields) {
  const count = Number(fields[1]);
  if (!Number.isInteger(count) || count < 0 || count > 255 ||
      fields.length !== 2 + count * 2) {
    sequenceLoaded = false;
    taskSequence = [];
    activeStep = null;
    renderTaskSequence();
    setStatus("Invalid task array received from firmware.");
    return;
  }

  const tasks = [];
  for (let i = 0; i < count; i++) {
    const code = fields[2 + i * 2];
    const value = Number(fields[3 + i * 2]);
    const validValue = code === "LFR"
      ? Number.isInteger(value) && value >= 1 && value <= 255
      : (code === "RT" || code === "LT") &&
        Number.isInteger(value) && value >= 1 && value <= 180;
    if (!validValue) {
      sequenceLoaded = false;
      taskSequence = [];
      activeStep = null;
      renderTaskSequence();
      setStatus(`Invalid task at position ${i + 1} in firmware response.`);
      return;
    }
    tasks.push({ code, value });
  }

  taskSequence = tasks;
  sequenceLoaded = true;
  renderTaskSequence();
}

function handleLine(line) {
  if (line.startsWith("@T,")) {
    handleTelemetry(line.split(","));
  } else if (line.startsWith("@S,")) {
    const fields = line.split(",");
    if (fields.length < 11) return;
    const threshold = Number(fields[1]);
    const blackIsHigh = fields[2] === "1";
    for (let i = 0; i < 8; i++) {
      const reading = Number(fields[i + 3]);
      const onBlack = blackIsHigh ? reading >= threshold : reading <= threshold;
      byId(`sensorValue${i}`).textContent = fields[i + 3];
      byId(`sensorCell${i}`).classList.toggle("active", onBlack);
    }
  } else if (line.startsWith("@Q,")) {
    handleTaskSequence(line.split(","));
  } else if (line.startsWith("@ACK,")) {
    const [status, ...details] = line.slice(5).split(",");
    if (status === "CONFIG_SAVED") {
      setStatus("EEPROM written successfully — settings saved.");
    } else if (status === "RUN") {
      runPending = false;
      running = true;
      byId("runState").textContent = "RUNNING";
      setStatus("Running the confirmed hardcoded task array.");
    } else if (status === "EEPROM_BLANKED") {
      eepromBlankPending = false;
      settingsLoaded = false;
      setStatus(`EEPROM blanked and verified (${details[0] || "all"} bytes). Saved settings reset; task array unchanged.`);
    } else if (status === "STOP") {
      runPending = false;
      running = false;
      activeStep = null;
      byId("runState").textContent = "STOPPED";
      updateActiveTask();
      setStatus("Sequence stopped.");
    } else if (status === "SEQUENCE_DONE") {
      runPending = false;
      running = false;
      activeStep = null;
      byId("runState").textContent = "STOPPED";
      updateActiveTask();
      setStatus("Task array complete; motors stopped.");
    }
    updateControls();
  } else if (line.startsWith("@ERR,")) {
    const error = line.slice(5);
    setStatus(`Error: ${error}`);
    running = false;
    runPending = false;
    eepromBlankPending = false;
    activeStep = null;
    byId("runState").textContent = "STOPPED";
    updateActiveTask();
    updateControls();
  }
}

async function readSerial(activeReader) {
  try {
    while (connected && activeReader === reader) {
      const { value, done } = await activeReader.read();
      if (done) break;
      receiveBuffer += decoder.decode(value, { stream: true });
      let newline = receiveBuffer.indexOf("\n");
      while (newline !== -1) {
        const line = receiveBuffer.slice(0, newline).trim();
        receiveBuffer = receiveBuffer.slice(newline + 1);
        if (line) handleLine(line);
        newline = receiveBuffer.indexOf("\n");
      }
    }
  } catch (error) {
    if (connected) setStatus(`Serial read failed: ${error.message}`);
  }
}

async function connect() {
  if (!("serial" in navigator)) {
    setStatus("Web Serial needs Chrome or Edge on localhost.");
    return;
  }
  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    reader = port.readable.getReader();
    writer = port.writable.getWriter();
    connected = true;
    running = false;
    runPending = false;
    eepromBlankPending = false;
    settingsLoaded = false;
    sequenceLoaded = false;
    taskSequence = [];
    activeStep = null;
    receiveBuffer = "";
    renderTaskSequence();
    setConnection("Connected · 115200 baud", true);
    setStatus("Loading saved settings and compiled task array...");
    readSerial(reader);
    await sendCommand("GET");
  } catch (error) {
    setStatus(`Connection failed: ${error.message}`);
    await disconnect();
  }
}

async function disconnect() {
  if (writer && (running || runPending)) {
    try {
      await sendCommand("STOP");
    } catch (error) {
      console.warn("Could not send STOP before closing the port.", error);
    }
  }
  connected = false;
  running = false;
  runPending = false;
  eepromBlankPending = false;
  const activeReader = reader;
  const activeWriter = writer;
  reader = null;
  writer = null;
  try {
    await commandQueue;
  } catch (error) {
    console.warn("Pending serial write failed during disconnect.", error);
  }
  if (activeReader) {
    try {
      await activeReader.cancel();
    } catch (error) {
      console.warn("Serial reader cancellation failed.", error);
    }
    activeReader.releaseLock();
  }
  if (activeWriter) activeWriter.releaseLock();
  if (port) {
    try {
      await port.close();
    } catch (error) {
      setStatus(`Port close failed: ${error.message}`);
    }
  }
  port = null;
  settingsLoaded = false;
  sequenceLoaded = false;
  taskSequence = [];
  activeStep = null;
  renderTaskSequence();
  setConnection("Disconnected", false);
}

function getSettingsCommand() {
  const left = Number(byId("leftPwm").value);
  const right = Number(byId("rightPwm").value);
  const threshold = Number(byId("blackThreshold").value);
  const polarity = byId("blackIsHigh").value;
  if (!Number.isInteger(left) || left < 0 || left > 255 ||
      !Number.isInteger(right) || right < 0 || right > 255 ||
      !Number.isInteger(threshold) || threshold < 0 || threshold > 1023) {
    throw new Error("Enter motor PWM values from 0–255 and threshold from 0–1023.");
  }
  return `CONFIG,${left},${right},${threshold},${polarity}`;
}

async function applySettings() {
  try {
    await sendCommand(getSettingsCommand());
  } catch (error) {
    setStatus(error.message);
  }
}

async function refreshTaskSequence() {
  sequenceLoaded = false;
  taskSequence = [];
  activeStep = null;
  renderTaskSequence();
  try {
    setStatus("Reading the compiled task array from the robot...");
    await sendCommand("TASKS");
  } catch (error) {
    setStatus(error.message);
  }
}

async function runSequence() {
  if (!sequenceLoaded || taskSequence.length === 0 || running || runPending) return;
  runPending = true;
  updateControls();
  setStatus("Starting the confirmed hardcoded task array...");
  try {
    await sendCommand("RUN");
  } catch (error) {
    runPending = false;
    updateControls();
    setStatus(error.message);
  }
}

function stopRun() {
  if (connected && (running || runPending)) {
    sendCommand("STOP").catch((error) => setStatus(error.message));
  }
}

async function blankEeprom() {
  if (!connected || running || runPending || eepromBlankPending) return;
  const confirmed = window.confirm(
    "This erases the Mega's entire EEPROM, including saved settings and data from other sketches. The hardcoded task array is not affected. Continue?"
  );
  if (!confirmed) return;
  eepromBlankPending = true;
  updateControls();
  setStatus("Erasing and verifying the entire EEPROM...");
  try {
    await sendCommand("BLANK_EEPROM");
  } catch (error) {
    eepromBlankPending = false;
    updateControls();
    setStatus(error.message);
  }
}

byId("connectButton").addEventListener("click", () => {
  if (connected) disconnect();
  else connect();
});
byId("applySettings").addEventListener("click", applySettings);
byId("refreshTasks").addEventListener("click", refreshTaskSequence);
byId("runSequence").addEventListener("click", runSequence);
byId("stopRun").addEventListener("click", stopRun);
byId("blankEeprom").addEventListener("click", blankEeprom);

window.addEventListener("keydown", (event) => {
  if (event.code === "Space" && !(event.target instanceof HTMLInputElement)) {
    event.preventDefault();
    stopRun();
  }
});
window.addEventListener("blur", stopRun);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopRun();
});
setInterval(() => {
  if (connected && running) {
    sendCommand("HEARTBEAT").catch((error) => setStatus(error.message));
  }
}, 300);
if ("serial" in navigator) {
  navigator.serial.addEventListener("disconnect", () => {
    if (port) disconnect();
  });
}
