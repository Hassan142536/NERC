"use strict";

const byId = (id) => document.getElementById(id);
const encoder = new TextEncoder();
const decoder = new TextDecoder();
const directionKeys = new Set(["w", "a", "s", "d"]);

let port = null;
let reader = null;
let writer = null;
let commandQueue = Promise.resolve();
let connected = false;
let activeDirection = null;
let receiveBuffer = "";

function setConnection(message, isConnected) {
  const element = byId("connection");
  element.textContent = message;
  element.classList.toggle("connected", isConnected);
  byId("connectButton").textContent = isConnected ? "Disconnect" : "Connect USB";
  for (const id of ["clearButton", "stopButton", "stopAllButton", "speed"]) {
    byId(id).disabled = !isConnected;
  }
  document.querySelectorAll("[data-direction]").forEach((button) => {
    button.disabled = !isConnected;
  });
}

function setStatus(message) {
  byId("status").textContent = message;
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

function handleLine(line) {
  if (line.startsWith("@T,")) {
    const fields = line.split(",");
    if (fields.length < 6) return;
    byId("count").textContent = fields[1];
    byId("sensor").textContent = fields[2] === "1" ? "DETECTED" : "CLEAR";
    byId("motorOutput").textContent = `${fields[3]} / ${fields[4]}`;
    byId("direction").textContent = fields[5] === "-" ? "STOP" : fields[5];
  } else if (line.startsWith("@ACK,")) {
    setStatus(line.slice(5));
  } else if (line.startsWith("@ERR,")) {
    setStatus(`Error: ${line.slice(5)}`);
    if (line.includes("DRIVE_TIMEOUT")) activeDirection = null;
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
    receiveBuffer = "";
    setConnection("Connected · 115200 baud", true);
    setStatus("USB connected. Hold WASD to move.");
    readSerial(reader);
  } catch (error) {
    setStatus(`Connection failed: ${error.message}`);
    await disconnect();
  }
}

async function disconnect() {
  if (writer && activeDirection) {
    try {
      await sendCommand("STOP");
    } catch (error) {
      console.warn("Could not send STOP before closing the port.", error);
    }
  }

  connected = false;
  activeDirection = null;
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
  setConnection("Disconnected", false);
}

function startMoving(direction) {
  if (!connected || activeDirection === direction) return;
  activeDirection = direction;
  sendCommand(`MOVE,${direction},${byId("speed").value}`)
    .catch((error) => setStatus(error.message));
}

function stopMoving() {
  if (!activeDirection) return;
  activeDirection = null;
  if (connected) sendCommand("STOP").catch((error) => setStatus(error.message));
}

function isTypingTarget(target) {
  return target instanceof HTMLElement &&
    (target.isContentEditable || ["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName));
}

window.addEventListener("keydown", (event) => {
  if (isTypingTarget(event.target)) return;
  const key = event.key.toLowerCase();
  if (directionKeys.has(key)) {
    event.preventDefault();
    startMoving(key.toUpperCase());
  } else if (event.code === "Space") {
    event.preventDefault();
    stopMoving();
  }
});

window.addEventListener("keyup", (event) => {
  if (activeDirection && event.key.toUpperCase() === activeDirection) {
    stopMoving();
  }
});

window.addEventListener("blur", stopMoving);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopMoving();
});

document.querySelectorAll("[data-direction]").forEach((button) => {
  const direction = button.dataset.direction;
  button.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    startMoving(direction);
  });
  button.addEventListener("pointerup", stopMoving);
  button.addEventListener("pointerleave", stopMoving);
});

byId("speed").addEventListener("input", () => {
  byId("speedValue").value = byId("speed").value;
  if (activeDirection) {
    sendCommand(`MOVE,${activeDirection},${byId("speed").value}`)
      .catch((error) => setStatus(error.message));
  }
});

byId("connectButton").addEventListener("click", () => {
  if (connected) disconnect();
  else connect();
});

byId("stopButton").addEventListener("click", stopMoving);
byId("stopAllButton").addEventListener("click", stopMoving);
byId("clearButton").addEventListener("click", () => {
  sendCommand("CLEAR").catch((error) => setStatus(error.message));
});

setInterval(() => {
  if (connected && activeDirection) {
    sendCommand("HEARTBEAT").catch((error) => setStatus(error.message));
  }
}, 300);

navigator.serial?.addEventListener("disconnect", () => {
  if (port) disconnect();
});
