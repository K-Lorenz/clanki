import { createAudio } from './audio.js';
import { createSimulator } from './simulator.js';

const AGENT = 'agent_2201m91emx35fq198hj4vp0x7hcp';
const ENDPOINT = 'wss://api.elevenlabs.io/v1/convai/conversation?agent_id=' + AGENT;
const GREETING = 'Ja…? Was brauchst du denn von mir?';
const WAVE_CUES = new Set(['curious', 'happy', 'excited', 'confused', 'disappointed', 'worried',
  'surprised', 'sleepy', 'stopped', 'offering', 'picking', 'wake']);

export function createSession({ onState, onFace, onLine, onCommand, onError, onMuted }) {
  let live = null;
  let speaker = null;
  let previewTimer;
  let lineId = 0;
  let muted = false;
  let hotspotConnected = true;
  let robotFace = 'idle';

  function showRobotFace(clip) {
    robotFace = clip;
    if (hotspotConnected) onFace(clip);
  }
  function setHotspotConnected(connected) {
    if (connected === hotspotConnected) return;
    hotspotConnected = connected;
    if (!connected) speaker?.stopCues();
    onFace(connected ? robotFace : 'no_hotspot');
  }

  const simulator = createSimulator({
    onCommand,
    onEvent(event) {
      if (event.type === 'emote') {
        showRobotFace(event.emote);
        if (hotspotConnected) speaker?.cue(event.cue, {priority: Boolean(event.priority)});
      } else if (event.type === 'status' && live?.ready) {
        send(live, {type: 'contextual_update', text: '[Simulationsstatus] ' + event.message});
      }
    }
  });

  function getSpeaker() {
    if (!speaker) speaker = createAudio({
      onSpeaking(active) {
        if (!live?.ready) return;
        const state = active ? 'speaking' : 'listening';
        onState(state);
        simulator.setVoice(state);
      },
      onError() { onError('Der Ton konnte nicht abgespielt werden. Prüfe das Ausgabegerät.'); }
    });
    return speaker;
  }

  function line(role, text, id = ++lineId) {
    if (text) onLine({id, role, text});
    return id;
  }
  function send(call, message) {
    if (live === call && call.ws?.readyState === WebSocket.OPEN) {
      call.ws.send(JSON.stringify(message));
    }
  }
  function setMuted(value) {
    muted = Boolean(value);
    for (const track of live?.stream?.getAudioTracks() || []) track.enabled = !muted;
    onMuted(muted);
  }
  function end() {
    clearTimeout(previewTimer);
    const call = live;
    live = null;
    if (call) {
      clearTimeout(call.timeout);
      for (const track of call.stream?.getTracks() || []) track.stop();
      if (call.capture) {
        call.capture.port.onmessage = null;
        call.capture.disconnect();
      }
      call.input?.disconnect();
      call.mic?.close().catch(() => {});
      if (call.ws && call.ws.readyState < WebSocket.CLOSING) call.ws.close(1000, 'Gespräch beendet');
    }
    simulator.setVoice('idle');
    simulator.reset();
    const output = speaker;
    speaker = null;
    output?.stop();
    if (output) void output.close().catch(() => {});
    setMuted(false);
    showRobotFace('idle');
    onState('idle');
  }
  function fail(call, message) {
    if (live !== call) return;
    end();
    onError(message);
  }
  function receive(call, msg) {
    if (live !== call) return;
    switch (msg.type) {
      case 'conversation_initiation_metadata': {
        const meta = msg.conversation_initiation_metadata_event;
        const rate = /^pcm_(\d+)$/.exec(meta?.agent_output_audio_format ?? 'pcm_16000');
        if (!rate || (meta?.user_input_audio_format ?? 'pcm_16000') !== 'pcm_16000') {
          fail(call, 'Der Agent hat ein inkompatibles Audioformat angefordert.'); return;
        }
        clearTimeout(call.timeout);
        call.rate = Number(rate[1]);
        call.ready = true;
        onState('listening');
        simulator.setVoice('listening');
        break;
      }
      case 'ping':
        send(call, {type: 'pong', event_id: msg.ping_event.event_id}); break;
      case 'audio': {
        const event = msg.audio_event;
        if (event.event_id == null || event.event_id > call.interrupted) {
          speaker?.enqueuePcm(event.audio_base_64, call.rate);
        }
        break;
      }
      case 'interruption':
        call.interrupted = Math.max(call.interrupted, msg.interruption_event?.event_id ?? -1);
        speaker?.interrupt(); break;
      case 'user_transcript': {
        const text = msg.user_transcription_event.user_transcript;
        if (text !== call.typed) line('user', text);
        call.typed = null; break;
      }
      case 'agent_response':
        call.lastAgent = line('agent', msg.agent_response_event.agent_response); break;
      case 'agent_response_correction':
        call.lastAgent = line('agent', msg.agent_response_correction_event.corrected_agent_response, call.lastAgent);
        break;
      case 'client_tool_call': {
        const {tool_name, tool_call_id, parameters} = msg.client_tool_call;
        let result = call.results.get(tool_call_id);
        if (!result) {
          try { result = simulator.invoke(tool_name, parameters || {}); }
          catch { result = {ok: false, message: 'Der Simulationsbefehl ist fehlgeschlagen.'}; }
          call.results.set(tool_call_id, result);
        }
        send(call, {type: 'client_tool_result', tool_call_id, result: result.message, is_error: !result.ok});
        break;
      }
      case 'error':
      case 'client_error':
        fail(call, 'ElevenLabs hat die Sitzung mit einem Fehler beendet.'); break;
    }
  }
  async function start() {
    if (live) return;
    clearTimeout(previewTimer);
    const call = {ready: false, rate: 16000, interrupted: -1, results: new Map()};
    live = call;
    onState('connecting');
    try {
      if (!navigator.mediaDevices?.getUserMedia) throw new Error('Das Mikrofon ist in diesem Browser nicht verfügbar. Öffne die Seite direkt in einem aktuellen Browser.');
      const output = getSpeaker();
      output.stop();
      const Audio = globalThis.AudioContext || globalThis.webkitAudioContext;
      call.mic = new Audio();
      await Promise.all([output.unlock(), call.mic.resume()]);
      if (live !== call) return;
      const stream = await navigator.mediaDevices.getUserMedia({audio: {
        channelCount: 1, echoCancellation: true, noiseSuppression: true, autoGainControl: true
      }});
      if (live !== call) { stream.getTracks().forEach(track => track.stop()); return; }
      call.stream = stream;
      await Promise.all([output.preload(), call.mic.audioWorklet.addModule(new URL('./microphone.js', import.meta.url))]);
      if (live !== call) return;
      call.input = call.mic.createMediaStreamSource(stream);
      call.capture = new AudioWorkletNode(call.mic, 'clanki-microphone');
      call.input.connect(call.capture);
      call.capture.connect(call.mic.destination); // Der Worklet erzeugt selbst nur stille Ausgabe.
      call.capture.port.onmessage = ({data}) => {
        if (live !== call || !call.ready || call.ws.readyState !== WebSocket.OPEN) return;
        if (call.ws.bufferedAmount > 192000) return;
        const pcm = new Uint8Array(data);
        if (muted || output.shouldMuteMic()) pcm.fill(0);
        send(call, {user_audio_chunk: btoa(String.fromCharCode(...pcm))});
      };
      const ws = new WebSocket(ENDPOINT);
      call.ws = ws;
      call.timeout = setTimeout(() => fail(call, 'ElevenLabs antwortet gerade nicht. Starte das Gespräch erneut.'), 20000);
      ws.onopen = () => send(call, {type: 'conversation_initiation_client_data',
        dynamic_variables: {greeting: GREETING}});
      ws.onmessage = ({data}) => {
        try { receive(call, JSON.parse(data)); }
        catch { fail(call, 'Die Antwort von ElevenLabs konnte nicht verarbeitet werden.'); }
      };
      ws.onerror = () => fail(call, 'Die Verbindung zu ElevenLabs ist fehlgeschlagen. Prüfe deine Internetverbindung.');
      ws.onclose = ({code}) => {
        if (live !== call) return;
        if (code !== 1000 && code !== 1005) fail(call, 'ElevenLabs hat die Verbindung getrennt. Du kannst erneut starten.');
        else end();
      };
    } catch (error) {
      const msg = {NotAllowedError: 'Bitte erlaube den Mikrofonzugriff für diese Seite und starte erneut.',
        NotFoundError: 'Es wurde kein Mikrofon gefunden.', NotReadableError: 'Das Mikrofon ist gerade nicht verfügbar.'};
      fail(call, msg[error.name] || error.message || 'Das Gespräch konnte nicht gestartet werden.');
    }
  }
  function sendText(value) {
    const text = String(value).trim();
    if (!text || !live?.ready) return false;
    live.typed = text;
    send(live, {type: 'user_message', text});
    line('user', text);
    return true;
  }
  async function preview(clip) {
    if (live || !hotspotConnected) return;
    const output = getSpeaker();
    try {
      await output.unlock();
      await output.preload();
      if (live || output !== speaker || !hotspotConnected) return;
      clearTimeout(previewTimer);
      showRobotFace(clip);
      const cue = clip === 'listening' ? 'wake' : clip;
      output.cue(WAVE_CUES.has(cue) ? cue : null);
      previewTimer = setTimeout(() => { if (!live) showRobotFace('idle'); }, 1700);
    } catch { onError('Die Tonvorschau konnte nicht gestartet werden.'); }
  }
  return {start, end, setMuted, setHotspotConnected, sendText, preview};
}
