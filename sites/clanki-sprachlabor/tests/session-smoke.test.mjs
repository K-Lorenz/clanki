import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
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
    async decodeAudioData(bytes) { return { duration: 0.1, cue: new TextDecoder().decode(bytes) }; }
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
      node.start = (when) => {
        const playback = { when, duration: node.buffer.duration, cue: node.buffer.cue, stopped: false };
        this.playbacks.push(playback);
        node.stop = () => { playback.stopped = true; };
      };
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
      return new Response(new URL(target).pathname.split("/").pop().replace(/\.wav$/, ""));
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
  const speech = contexts.flatMap(context => context.playbacks).find(playback => playback.duration === 2 / 16000);
  const before = contexts.flatMap(context => context.playbacks).length;
  await session.preview("excited", {updateFace: false});
  session.cancelPreview();
  assert.equal(contexts.flatMap(context => context.playbacks).length, before, "gallery stays silent during a call");
  assert.equal(speech.stopped, false, "closing the gallery keeps live speech playing");
  socket.receive({ type: "interruption", interruption_event: { event_id: 2 } });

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
  assert.match(JSON.stringify(payloads("onFace")), /searching|curious/);
  assert.deepEqual(payloads("onError"), []);

  await session.end();
  assert.equal(track.stopped, true);
  assert.equal(worklets[0].port.onmessage, null);
  assert.equal(socket.readyState, socket.constructor.CLOSED);
  assert.ok(contexts.every(({ state }) => state === "closed"), "microphone and output contexts are closed");
  assert.match(JSON.stringify(payloads("onState").at(-1)), /idle/);
});

test("direct text and final speech work with an older provider agent and deduplicate callbacks", async t => {
  const {sockets} = installBrowserMocks(t);
  const {session, payloads} = await recordSession();
  t.after(() => session.end());
  await session.start();
  const ws = sockets[0];
  ws.open();
  ws.receive({type:'conversation_initiation_metadata', conversation_initiation_metadata_event:{}});
  const commands = () => payloads('onCommand').map(([c]) => c);
  const transcript = (text,id) => ws.receive({type:'user_transcript',user_transcription_event:{user_transcript:text,event_id:id}});
  const tool = (id,name,args={}) => {
    ws.receive({type:'client_tool_call',client_tool_call:{tool_call_id:id,tool_name:name,parameters:args}});
    return ws.sent.at(-1);
  };
  assert.ok(session.sendText('Fahr nach vorn'));
  assert.equal(commands().at(-1).name,'move');
  assert.equal(commands().at(-1).status,'running');
  assert.deepEqual(payloads('onFace').at(-1),['forward']);
  transcript('Stopp!', 1);
  assert.deepEqual(commands().slice(-2).map(c => [c.name,c.status]), [['move','cancelled'],['stop','done']]);
  assert.deepEqual(payloads('onFace').at(-1),['stopped']);
  const count = commands().length;
  transcript('Stopp!', 1);
  assert.equal(tool('stop-1','stop').is_error,false);
  assert.equal(tool('stop-1','stop').is_error,false);
  assert.equal(tool('late-move','move',{direction:'forward'}).is_error,true);
  assert.equal(commands().length,count);
  transcript('Stopp!', 2);
  assert.equal(commands().length,count+1,'same words with a fresh utterance are a new command');
  session.sendText('Dreh dich links um dreißig Grad.');
  const turns = () => commands().filter(c => c.name === 'turn' && c.status === 'running');
  assert.equal(turns().at(-1).args.degrees,30);
  transcript('Dreh dich links um dreißig Grad.', 3);
  assert.equal(tool('turn-1','turn',{direction:'left',degrees:90}).is_error,false);
  assert.equal(turns().length,1);
  session.sendText('Stopp!');
  session.sendText('Licht an!');
  assert.deepEqual(payloads('onFace').at(-1),['light_on']);
  const lightCount = commands().length;
  transcript('Licht an!',4);
  assert.equal(commands().length,lightCount);
  session.sendText('Gib mir einen Fistbump');
  assert.deepEqual(payloads('onFace').at(-1),['fistbump']);
  session.sendText('Was bedeutet „Stopp“?');
  assert.equal(tool('unwanted','stop').is_error,true);
  assert.equal(commands().at(-1).name,'fistbump');
  assert.ok(ws.sent.some(m => m.type==='contextual_update' && m.text.includes('Licht eingeschaltet')));
});

test("gallery covers all 23 emotes with their real Pi cue or silence", async () => {
  const { cueForFace } = await import("../public/lab/session.js");
  const manifest = JSON.parse(await readFile(new URL("../public/lab/faces/manifest.json", import.meta.url), "utf8"));
  const faces = Object.keys(manifest.clips);
  assert.equal(faces.length, 23);
  for (const gesture of ["light_on", "fistbump"]) {
    assert.equal(manifest.clips[gesture].group, "movement");
    assert.equal(cueForFace(gesture), null);
  }
  const audible = faces.filter(face => cueForFace(face));
  assert.deepEqual(audible.sort(), ["confused", "curious", "disappointed", "excited", "happy", "listening",
    "offering", "picking", "sleepy", "stopped", "surprised", "worried"]);
  for (const face of audible) assert.equal(cueForFace(face), face === "listening" ? "wake" : face);
});

test("latest gallery selection wins and preview sounds stay separated", async t => {
  const { contexts } = installBrowserMocks(t);
  const { session, payloads } = await recordSession();
  t.after(() => session.end());
  const fetchSound = globalThis.fetch;
  let release;
  const gate = new Promise(resolve => { release = resolve; });
  globalThis.fetch = async (...args) => { await gate; return fetchSound(...args); };
  const gallery = {updateFace: false};

  const first = session.preview("happy", gallery);
  const last = session.preview("curious", gallery);
  const speaker = contexts[0];
  speaker.currentTime = 2;
  release();
  await Promise.all([first, last]);
  await setImmediate();
  assert.deepEqual(speaker.playbacks.map(p => p.cue), ["curious"]);
  assert.deepEqual(payloads("onFace"), [], "gallery never updates the conversation face");

  const cut = speaker.playbacks[0].when + 0.04;
  speaker.currentTime = cut;
  await session.preview("forward", gallery);
  assert.equal(speaker.playbacks[0].stopped, true, "selecting a silent face clears its predecessor");
  await session.preview("excited", gallery);
  await session.preview("listening", gallery);
  assert.equal(speaker.playbacks.length, 1, "new cues wait for the gap");
  speaker.currentTime = cut + 0.51;
  t.mock.timers.tick(510);
  assert.deepEqual(speaker.playbacks.map(p => p.cue), ["curious", "wake"]);
  assert.ok(speaker.playbacks[1].when >= cut + 0.5);

  speaker.currentTime = speaker.playbacks[1].when + 0.04;
  await session.preview("happy");
  assert.deepEqual(payloads("onFace").at(-1), ["happy"], "main quick preview still shows the emote");
  session.cancelPreview();
  assert.deepEqual(payloads("onFace").at(-1), ["idle"]);
  speaker.currentTime += 2;
  t.mock.timers.tick(2000);
  assert.equal(speaker.playbacks.length, 2, "leaving the preview clears a queued chirp");
  speaker.currentTime += 46;
  t.mock.timers.tick(46000);
  assert.deepEqual(payloads("onFace").at(-1), ["sleepy"]);
  assert.equal(speaker.playbacks.length, 2, "the sleeping simulator never plays sounds outside a call");
});

test("starting a call cancels an in-flight preview and hangup releases a late microphone grant", { timeout: 5000 }, async (t) => {
  let grantPermission;
  const { sockets, track, devices, contexts } = installBrowserMocks(t, (stream) => new Promise((resolve) => {
    grantPermission = () => resolve(stream);
  }));
  const { session, payloads } = await recordSession();
  t.after(() => session.end());

  const audition = session.preview("happy", {updateFace: false});
  const starting = session.start();
  await setImmediate();
  await audition;
  assert.deepEqual(contexts.flatMap(context => context.playbacks), []);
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
