// One Web Audio timeline for ElevenLabs PCM and Clanki's locally generated chirps.
export const CHIRP_GAP_SECONDS = 0.5;
const START_LEAD = 0.018;
const MIC_TAIL = 0.09;
// A quick hangup followed by a new call or preview can create a new audio clock.
let previousEndMs = -Infinity;
let previousChirpEndMs = -Infinity;
const CUE_NAMES = [
  "wake", "curious", "happy", "excited", "confused", "disappointed",
  "worried", "surprised", "sleepy", "stopped", "offering", "picking",
];

export function cueForFace(clip) {
  if (clip === 'listening') return 'wake';
  return CUE_NAMES.includes(clip) ? clip : null;
}

function pcmBytes(value) {
  if (typeof value === "string") {
    const data = atob(value);
    return Uint8Array.from(data, (character) => character.charCodeAt(0));
  }
  if (value instanceof ArrayBuffer) return new Uint8Array(value);
  if (ArrayBuffer.isView(value)) return new Uint8Array(value.buffer, value.byteOffset, value.byteLength);
  throw new TypeError("Für die Sprachausgabe werden PCM16-Daten erwartet.");
}

/**
 * Call unlock() from a user gesture. Audio input is signed little-endian mono PCM16.
 * Use cue(null) on silent emote changes. A priority wake cue plays before a queued greeting.
 * shouldMuteMic() checks whether the most recent microphone block could contain a local chirp.
 */
export function createAudio({ onSpeaking = () => {}, onError = () => {} } = {}) {
  let context = null;
  let timer;
  let speaking = false;
  let lastEnded = -Infinity;
  let chirpEnd = -Infinity;
  let muteFrom = Infinity;
  let muteUntil = -Infinity;
  let pendingCue = null;
  let priorityCue = null;
  let queuedSpeech = [];
  const rawAssets = new Map();
  const decoded = new Map();
  const sources = new Map();

  function reportSpeaking(active) {
    if (active !== speaking) {
      speaking = active;
      onSpeaking(active);
    }
  }

  function requestAsset(name) {
    if (!rawAssets.has(name)) {
      const request = fetch(new URL(`./sounds/${name}.wav`, import.meta.url))
        .then((response) => {
          if (!response.ok) throw new Error(`Roboterton ${name} ist nicht verfügbar.`);
          return response.arrayBuffer();
        })
        .catch((error) => {
          onError(error);
          return null;
        });
      rawAssets.set(name, request);
    }
    return rawAssets.get(name);
  }

  function preload() {
    return Promise.all(CUE_NAMES.map(requestAsset));
  }

  function decodeAssets(target) {
    for (const name of CUE_NAMES) {
      requestAsset(name).then(async (bytes) => {
        if (context !== target) return;
        let clip = null;
        try {
          if (bytes) clip = await target.decodeAudioData(bytes.slice(0));
        } catch (error) {
          if (context === target) onError(error);
        }
        if (context === target) {
          decoded.set(name, clip);
          pump();
        }
      });
    }
  }

  async function unlock() {
    if (!context) {
      const AudioContext = globalThis.AudioContext ?? globalThis.webkitAudioContext;
      if (!AudioContext) throw new Error("Dieser Browser unterstützt keine Web-Audio-Ausgabe.");
      context = new AudioContext();
      const wallNow = performance.now();
      lastEnded = context.currentTime + (previousEndMs - wallNow) / 1000;
      chirpEnd = context.currentTime + (previousChirpEndMs - wallNow) / 1000;
      context.addEventListener("statechange", pump);
      decodeAssets(context);
    }
    if (context.state !== "running") await context.resume();
    pump();
    return context;
  }

  function play(buffer, start, kind) {
    const source = context.createBufferSource();
    const end = start + buffer.duration;
    source.buffer = buffer;
    source.connect(context.destination);
    sources.set(source, { kind, start, end });
    source.onended = () => {
      if (!sources.delete(source)) return;
      lastEnded = Math.max(lastEnded, end);
      source.disconnect();
      pump();
    };
    source.start(start);
    if (kind === "cue") {
      chirpEnd = end;
      const latency = (context.baseLatency || 0) + (context.outputLatency || 0);
      muteFrom = start - START_LEAD;
      muteUntil = end + latency + MIC_TAIL;
    }
    return end;
  }

  function queueSpeech(now) {
    if (!queuedSpeech.length) return;
    let tail = -Infinity;
    for (const item of sources.values()) {
      if (item.kind === "speech") tail = Math.max(tail, item.end);
    }
    let cursor = Math.max(tail > now ? tail : now + START_LEAD, chirpEnd + CHIRP_GAP_SECONDS);
    for (const { bytes, sampleRate } of queuedSpeech) {
      const frames = bytes.byteLength / 2;
      const buffer = context.createBuffer(1, frames, sampleRate);
      const samples = buffer.getChannelData(0);
      const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
      for (let frame = 0; frame < frames; frame += 1) samples[frame] = view.getInt16(frame * 2, true) / 32768;
      cursor = play(buffer, cursor, "speech");
    }
    queuedSpeech = [];
  }

  function tryCue(candidate, now, wallTime) {
    if (!candidate || candidate.expires <= wallTime) return { candidate: null, next: Infinity };
    const clip = decoded.get(candidate.name);
    if (clip === null) return { candidate: null, next: Infinity };
    const expiry = now + (candidate.expires - wallTime) / 1000;
    if (!clip) return { candidate, next: expiry };
    let tail = Math.max(lastEnded, chirpEnd);
    for (const item of sources.values()) tail = Math.max(tail, item.end);
    const start = Math.max(now + START_LEAD, tail + CHIRP_GAP_SECONDS);
    if (start <= now + START_LEAD) {
      play(clip, start, "cue");
      return { candidate: null, next: Infinity };
    }
    return { candidate, next: Math.min(start - START_LEAD, expiry) };
  }

  function pump() {
    clearTimeout(timer);
    if (context?.state !== "running") {
      reportSpeaking(false);
      return;
    }
    const now = context.currentTime;
    const wallTime = performance.now();
    const priority = tryCue(priorityCue, now, wallTime);
    priorityCue = priority.candidate;
    let next = priority.next;
    if (!priorityCue) {
      queueSpeech(now);
      const result = tryCue(pendingCue, now, wallTime);
      pendingCue = result.candidate;
      next = Math.min(next, result.next);
    }
    let active = false;
    for (const item of sources.values()) {
      if (item.kind !== "speech") continue;
      if (item.start > now) next = Math.min(next, item.start);
      else if (item.end > now) {
        active = true;
        next = Math.min(next, item.end);
      }
    }
    if (Number.isFinite(next)) timer = setTimeout(pump, Math.max(2, Math.ceil((next - now) * 1000)));
    reportSpeaking(active);
  }

  function enqueuePcm(value, sampleRate = 16000) {
    try {
      const bytes = pcmBytes(value);
      if (!bytes.byteLength) return;
      if (bytes.byteLength % 2 || !Number.isInteger(sampleRate) || sampleRate < 8000 || sampleRate > 96000) {
        throw new RangeError("Ungültige PCM16-Daten oder Abtastrate.");
      }
      queuedSpeech.push({ bytes, sampleRate });
      pump();
    } catch (error) {
      queuedSpeech = [];
      onError(error);
    }
  }

  function cue(name, { priority = false } = {}) {
    const candidate = CUE_NAMES.includes(name) ? { name, expires: performance.now() + (priority ? 5000 : 2100) } : null;
    if (priority && candidate) {
      priorityCue = candidate;
      pendingCue = null;
    } else {
      pendingCue = candidate;
    }
    pump();
  }

  function cancelSources(speechOnly) {
    const now = context?.currentTime ?? 0;
    for (const [source, item] of sources) {
      if (speechOnly && item.kind !== "speech") continue;
      sources.delete(source);
      source.onended = null;
      source.stop();
      source.disconnect();
      const playedEnd = item.start <= now ? Math.min(now, item.end) : -Infinity;
      lastEnded = Math.max(lastEnded, playedEnd);
      if (item.kind === "cue") {
        chirpEnd = playedEnd;
        const latency = (context.baseLatency || 0) + (context.outputLatency || 0);
        muteUntil = Number.isFinite(playedEnd) ? playedEnd + latency + MIC_TAIL : -Infinity;
      }
    }
  }

  function interrupt() {
    queuedSpeech = [];
    cancelSources(true);
    pump();
  }

  function stop() {
    pendingCue = priorityCue = null;
    queuedSpeech = [];
    cancelSources(false);
    pump();
  }

  function shouldMuteMic(captureSeconds = 0.13) {
    if (context?.state !== "running") return false;
    const now = context.currentTime;
    return now >= muteFrom && now - captureSeconds < muteUntil;
  }

  async function close() {
    stop();
    clearTimeout(timer);
    const target = context;
    if (target) {
      const wallNow = performance.now();
      previousEndMs = wallNow + (lastEnded - target.currentTime) * 1000;
      previousChirpEndMs = wallNow + (chirpEnd - target.currentTime) * 1000;
    }
    context = null;
    decoded.clear();
    lastEnded = chirpEnd = muteUntil = -Infinity;
    muteFrom = Infinity;
    if (target) {
      target.removeEventListener("statechange", pump);
      if (target.state !== "closed") await target.close();
    }
  }

  return { unlock, preload, enqueuePcm, cue, interrupt, stop, shouldMuteMic, close };
}
