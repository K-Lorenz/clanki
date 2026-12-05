import assert from "node:assert/strict";
import { setImmediate } from "node:timers/promises";
import test from "node:test";

const AGENT_ID = "agent_2201m91emx35fq198hj4vp0x7hcp";

function installBrowserMocks(t, requestStream) {
  t.mock.timers.enable({ apis: ["setTimeout", "setInterval"] });
  const sockets = [];
  const contexts = [];
  const worklets = [];
  const track = { enabled: true, stopped: false, stop() { this.stopped = true; } };
  const stream = { getTracks: () => [track], getAudioTracks: () => [track] };
  const devices = { getUserMedia: t.mock.fn(() => requestStream ? requestStream(stream) : Promise.resolve(stream)) };

  class MockSocket {
    static CONNECTING = 0;
    static OPEN = 1;
    static CLOSING = 2;
    static CLOSED = 3;

    constructor(url) {
      this.url = String(url);
      this.sent = [];
      this.readyState = MockSocket.CONNECTING;
      this.bufferedAmount = 0;
      sockets.push(this);
    }

    open() {
      this.readyState = MockSocket.OPEN;
      this.onopen?.({});
    }

    receive(message) {
      this.onmessage?.({ data: JSON.stringify(message) });
    }

    send(message) {
      assert.equal(this.readyState, MockSocket.OPEN, "writes require an open socket");
      this.sent.push(JSON.parse(message));
    }

    close() {
      this.readyState = MockSocket.CLOSED;
      this.onclose?.({ code: 1000, reason: "", wasClean: true });
    }
  }

  function audioNode() {
    return { connect() {}, disconnect() {}, start() {}, stop() {}, gain: { value: 1 } };
  }

  class MockAudioContext extends EventTarget {
    constructor({ sampleRate = 48000 } = {}) {
      super();
      this.state = "running";
      this.sampleRate = sampleRate;
      this.currentTime = 0;
      this.destination = audioNode();
      this.audioWorklet = { addModule: t.mock.fn(async () => {}) };
      this.playbacks = [];
      contexts.push(this);
    }

    async resume() { this.state = "running"; }
    async close() { this.state = "closed"; }
    async decodeAudioData() { return { duration: 0.1 }; }
    createMediaStreamSource() { return audioNode(); }
    createGain() { return audioNode(); }

    createBuffer(channels, samples, sampleRate) {
      assert.equal(channels, 1);
      const pcm = new Float32Array(samples);
      return {
        duration: samples / sampleRate,
        copyToChannel: (values) => pcm.set(values),
        getChannelData: () => pcm,
      };
    }

    createBufferSource() {
      const node = audioNode();
      node.start = (when) => this.playbacks.push({ when, duration: node.buffer.duration });
      return node;
    }
  }

  class MockAudioWorkletNode {
    constructor() {
      Object.assign(this, audioNode());
      this.port = { onmessage: null, close() {} };
      worklets.push(this);
    }

    capture(data) {
      assert.equal(typeof this.port.onmessage, "function", "worklet must route microphone samples");
      this.port.onmessage({ data });
    }
  }

  const replacements = {
    navigator: { mediaDevices: devices },
    isSecureContext: true,
    window: globalThis,
    WebSocket: MockSocket,
    AudioContext: MockAudioContext,
    AudioWorkletNode: MockAudioWorkletNode,
    fetch: async (target) => {
      assert.match(String(target), /^((file:\/\/\/.*\/lab)?(\.?\/)?)?(audio|assets|sounds)\//);
      return new Response(new Uint8Array(44));
    },
  };
  for (const [name, value] of Object.entries(replacements)) {
    const descriptor = Object.getOwnPropertyDescriptor(globalThis, name);
    Object.defineProperty(globalThis, name, { configurable: true, writable: true, value });
    t.after(() => {
      if (descriptor) Object.defineProperty(globalThis, name, descriptor);
      else delete globalThis[name];
    });
  }
  return { contexts, sockets, track, worklets, devices };
}

async function recordSession() {
  const { createSession } = await import("../public/lab/session.js");
  const events = [];
  const names = ["onState", "onFace", "onLine", "onCommand", "onError", "onMuted"];
  const session = createSession(Object.fromEntries(names.map((name) => [name, (...data) => events.push([name, ...data])])));
  const payloads = (name) => events.filter(([event]) => event === name).map(([, ...data]) => data);
  return { session, payloads };
}

test("voice session handles microphone, transcript, speech, simulated tools, mute, and hangup", { timeout: 5000 }, async (t) => {
  const { contexts, sockets, track, worklets, devices } = installBrowserMocks(t);
  const { session, payloads } = await recordSession();
  t.after(() => session.end());

  const starting = session.start();
  await setImmediate();
  assert.equal(devices.getUserMedia.mock.callCount(), 1);
  assert.equal(sockets.length, 1);
  const socket = sockets[0];
  const endpoint = new URL(socket.url);
  assert.equal(endpoint.origin, "wss://api.elevenlabs.io");
  assert.equal(endpoint.pathname, "/v1/convai/conversation");
  assert.equal(endpoint.searchParams.get("agent_id"), AGENT_ID);
  assert.equal(endpoint.searchParams.has("conversation_signature"), false);

  socket.open();
  socket.receive({
    type: "conversation_initiation_metadata",
    conversation_initiation_metadata_event: {
      conversation_id: "conv_mock",
      agent_output_audio_format: "pcm_16000",
      user_input_audio_format: "pcm_16000",
    },
  });
  await starting;
  assert.equal(socket.sent[0].type, "conversation_initiation_client_data");
  assert.match(JSON.stringify(payloads("onState")), /listening/);
  assert.equal(worklets.length, 1);

  for (const context of contexts) context.currentTime = 1;
  const microphone = new Int16Array([0, 900, -900, 0]);
  const sendMicrophone = () => worklets[0].capture(microphone.buffer.slice(0));
  const capturedBytes = () => Buffer.from(socket.sent.at(-1).user_audio_chunk, "base64");
  sendMicrophone();
  assert.deepEqual(capturedBytes(), Buffer.from(microphone.buffer));

  session.setMuted(true);
  assert.deepEqual(payloads("onMuted").at(-1), [true]);
  assert.equal(track.enabled, false);
  sendMicrophone();
  assert.deepEqual(capturedBytes(), Buffer.alloc(microphone.byteLength));
  session.setMuted(false);
  assert.deepEqual(payloads("onMuted").at(-1), [false]);
  assert.equal(track.enabled, true);
  sendMicrophone();
  assert.deepEqual(capturedBytes(), Buffer.from(microphone.buffer));

  socket.receive({ type: "user_transcript", user_transcription_event: { user_transcript: "Komm her." } });
  socket.receive({ type: "agent_response", agent_response_event: { agent_response: "Ich komme." } });
  assert.deepEqual(payloads("onLine").map(([{ role, text }]) => [role, text]), [
    ["user", "Komm her."],
    ["agent", "Ich komme."],
  ]);

  socket.receive({ type: "audio", audio_event: { audio_base_64: "AAAAAA==", event_id: 1 } });
  assert.ok(contexts.some(({ playbacks }) => playbacks.some(({ duration }) => duration === 2 / 16000)),
    "two received PCM samples are scheduled at 16 kHz");
  socket.receive({ type: "interruption", interruption_event: { event_id: 2 } });

  session.setHotspotConnected(false);
  const offlineFaces = payloads("onFace");
  assert.deepEqual(offlineFaces.at(-1), ["no_hotspot"]);
  assert.equal(track.enabled, true);
  socket.receive({
    type: "client_tool_call",
    client_tool_call: { tool_name: "come_here", tool_call_id: "call_move", parameters: {} },
  });
  socket.receive({
    type: "client_tool_call",
    client_tool_call: { tool_name: "what_do_you_see", tool_call_id: "call_see", parameters: {} },
  });
  await setImmediate();
  const results = socket.sent.filter(({ type }) => type === "client_tool_result");
  assert.deepEqual(results.map(({ tool_call_id }) => tool_call_id), ["call_move", "call_see"]);
  assert.ok(results.every(({ result, is_error }) => result && is_error === false));
  assert.notEqual(results[0].result, results[1].result);
  const commandLog = JSON.stringify(payloads("onCommand"));
  assert.match(commandLog, /come_here/);
  assert.match(commandLog, /what_do_you_see/);
  assert.deepEqual(payloads("onFace"), offlineFaces, "ongoing robot activity keeps the offline animation running");
  session.setMuted(true);
  session.setMuted(false);
  assert.deepEqual(payloads("onFace"), offlineFaces);
  session.setHotspotConnected(true);
  assert.match(payloads("onFace").at(-1)[0], /^searching$|^curious$/);
  assert.deepEqual(payloads("onError"), []);

  session.setHotspotConnected(false);
  await session.end();
  assert.deepEqual(payloads("onFace").at(-1), ["no_hotspot"], "hangup leaves simulated Wi-Fi unchanged");
  session.setHotspotConnected(true);
  assert.deepEqual(payloads("onFace").at(-1), ["idle"]);
  assert.equal(track.stopped, true);
  assert.equal(worklets[0].port.onmessage, null);
  assert.equal(socket.readyState, socket.constructor.CLOSED);
  assert.ok(contexts.every(({ state }) => state === "closed"), "microphone and output contexts are closed");
  assert.match(JSON.stringify(payloads("onState").at(-1)), /idle/);
});

test("hangup during microphone permission releases a late microphone grant", { timeout: 5000 }, async (t) => {
  let grantPermission;
  const { sockets, track, devices } = installBrowserMocks(t, (stream) => new Promise((resolve) => {
    grantPermission = () => resolve(stream);
  }));
  const { session, payloads } = await recordSession();
  t.after(() => session.end());

  const starting = session.start();
  await setImmediate();
  assert.equal(devices.getUserMedia.mock.callCount(), 1);
  await session.end();
  grantPermission();
  await starting;
  await setImmediate();

  assert.equal(track.stopped, true);
  assert.equal(sockets.length, 0);
  assert.match(JSON.stringify(payloads("onState").at(-1)), /idle/);
  assert.deepEqual(payloads("onError"), []);
});
