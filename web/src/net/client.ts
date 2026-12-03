import type { Command, ServerMsg } from "../protocol";
import { store } from "../store";

let ws: WebSocket | undefined;

/** JSON.parse reviver: the server sends non-finite numbers as these strings. */
function revive(_k: string, v: unknown) {
  if (typeof v === "string") {
    if (v === "Infinity") return Infinity;
    if (v === "-Infinity") return -Infinity;
    if (v === "NaN") return NaN;
  }
  return v;
}

/** Send a command to the server (no-op while disconnected). */
export function send(cmd: Command): boolean {
  if (ws?.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ type: "cmd", cmd }));
    return true;
  }
  return false;
}

/** WebSocket client with auto-reconnect (same origin, or the Vite dev proxy). */
export function connect(url = defaultUrl()) {
  let retry = 500;

  const open = () => {
    ws = new WebSocket(url);
    ws.onopen = () => {
      retry = 500;
      store.connected = true;
      store.emit("connection");
    };
    ws.onclose = () => {
      store.connected = false;
      store.emit("connection");
      setTimeout(open, retry);
      retry = Math.min(retry * 2, 5000);
    };
    ws.onerror = () => ws?.close();
    ws.onmessage = (ev) => {
      let msg: ServerMsg;
      try {
        msg = JSON.parse(ev.data, revive);
      } catch {
        return;
      }
      switch (msg.type) {
        case "system": store.setSystem(msg); break;
        case "tick": store.setTick(msg); break;
        case "planState": store.setPlanState(msg); break;
        case "prediction": store.setPrediction(msg); break;
        case "log": console.log(`[server:${msg.level}]`, msg.text); break;
        case "hello":
          store.source = msg.source; store.savedAt = msg.savedAt; store.saveTime = msg.saveTime; store.version = msg.version;
          store.emit("connection");
          break;
      }
    };
  };
  open();
}

function defaultUrl() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${location.host}/ws`;
}
