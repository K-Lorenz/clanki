import { createSession, cueForFace } from './session.js';
import { createGallery } from './gallery.js';

const byId = id => document.getElementById(id);
const canvas = byId('face');
const context = canvas.getContext('2d', {alpha: false});
const messages = byId('messages');
const lines = new Map();
const commands = new Map();
const names = {agent: 'Clanki', user: 'Du', system: 'System'};
const stateLabels = {idle: 'Gespräch inaktiv', connecting: 'Gesprächsaufbau …', listening: 'Clanki hört zu', speaking: 'Clanki spricht'};
const commandStatus = {running: 'Läuft', done: 'Ausgeführt', error: 'Fehler', cancelled: 'Abgebrochen'};
const timestamp = new Intl.DateTimeFormat('de-DE', {hour:'2-digit', minute:'2-digit', second:'2-digit'});
const sameDocument = location.pathname + location.search;
// Bei Auslieferung der Startseite unter / liegt das Sprite weiterhin im aktuellen Dokument.
document.querySelectorAll('use').forEach(use => {
  const fragment = use.getAttribute('href');
  if (fragment?.startsWith('#')) use.setAttribute('href', sameDocument + fragment);
});

let state = 'idle';
let muted = false;
let closing = false;
let timerInterval = null;
let startedAt = null;
let sending = false;
let samplePending = false;
let currentClip = 'idle';
let manifest;
let gallery;
let selectedTab;
let clipStart = performance.now();
let paintedFrame = '';
const images = new Map();
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');

function icon(button, name) {
  button.querySelector('use').setAttribute('href', sameDocument + '#i-' + name);
}

function showError(message) {
  for (const id of ['error', 'gallery-error']) {
    const box = byId(id);
    box.textContent = message instanceof Error ? message.message : String(message ?? '');
    box.hidden = !box.textContent;
  }
}

function setFrame(clip) {
  currentClip = clip || 'idle';
  clipStart = performance.now();
  paintedFrame = '';
  drawFace();
}

function drawFace(now = performance.now()) {
  if (!manifest || !context || document.hidden || selectedTab === 'emotes') return;
  const clip = Object.hasOwn(manifest.clips, currentClip) ? currentClip : 'idle';
  const info = manifest.clips[clip];
  if (byId('emotion').textContent !== info.label) {
    byId('emotion').textContent = info.label;
    canvas.setAttribute('aria-label', 'Clankis Gesicht – ' + info.label);
  }
  let image = images.get(clip);
  if (!image) {
    image = new Image();
    images.set(clip, image);
    if (images.size > 4) images.delete(images.keys().next().value);
    image.addEventListener('load', () => drawFace(), {once:true});
    image.src = 'faces/' + encodeURIComponent(clip) + '.png';
  }
  if (!image.complete || !image.naturalWidth) return;
  const frameNumber = reducedMotion.matches ? 0 : Math.floor(Math.max(0, now - clipStart) * manifest.fps / 1000);
  const frame = info.frames[frameNumber % info.frames.length];
  const key = clip + '/' + frame;
  if (key === paintedFrame) return;
  const [width, height] = manifest.size;
  context.drawImage(image, (frame % manifest.columns) * width, Math.floor(frame / manifest.columns) * height,
                    width, height, 0, 0, canvas.width, canvas.height);
  paintedFrame = key;
}

async function loadFace() {
  try {
    const response = await fetch('faces/manifest.json');
    if (!response.ok) throw new Error();
    manifest = await response.json();
    updateGallery();
    drawFace();
    setInterval(() => drawFace(), 1000 / manifest.fps);
  } catch {
    byId('gallery').replaceChildren();
    showError('Die Gesichtsanzeigen konnten nicht geladen werden. Lade die Seite bitte neu.');
  }
}

function formatTime() {
  const at = new Date();
  const item = document.createElement('time');
  item.dateTime = at.toISOString();
  item.textContent = timestamp.format(at);
  return item;
}

function addLine({id, role, text}) {
  if (typeof text !== 'string' || !text.trim()) return;
  const speaker = Object.hasOwn(names, role) ? role : 'system';
  const key = id == null ? Symbol() : speaker + '/' + id;
  const atBottom = messages.scrollHeight - messages.clientHeight - messages.scrollTop < 50;
  byId('conversation-empty').hidden = true;
  let line = lines.get(key);
  if (!line) {
    line = document.createElement('article');
    line.className = 'line ' + speaker;
    const header = document.createElement('header');
    const author = document.createElement('span');
    author.textContent = names[speaker];
    header.append(author, formatTime());
    line.append(header, document.createElement('p'));
    messages.append(line);
    lines.set(key, line);
  }
  line.lastChild.textContent = text;
  if (atBottom) messages.scrollTop = messages.scrollHeight;
}

function addCommand({id, name, args, status, detail}) {
  byId('commands-empty').hidden = true;
  let row = commands.get(id);
  if (!row) {
    row = document.createElement('article');
    row.className = 'command';
    const header = document.createElement('div');
    header.className = 'cmd-head';
    const flag = document.createElement('span');
    flag.className = 'cmd-state';
    header.append(document.createElement('code'), flag, formatTime());
    row.append(header, document.createElement('p'));
    byId('commands').prepend(row);
    commands.set(id, row);
  }
  if (name) {
    const params = Object.entries(args ?? {}).map(([key, value]) => key + '=' + JSON.stringify(value)).join(', ');
    row.querySelector('code').textContent = name + '(' + params + ')';
  }
  row.dataset.status = status;
  row.querySelector('.cmd-state').textContent = commandStatus[status] ?? status;
  if (detail != null) row.querySelector('p').textContent = String(detail);
}

function tickTimer() {
  if (startedAt == null) return;
  const seconds = Math.floor((performance.now() - startedAt) / 1000);
  byId('timer').textContent = [Math.floor(seconds / 60), seconds % 60].map(t => String(t).padStart(2, '0')).join(':');
}

function refreshControls() {
  const active = state !== 'idle';
  const connected = state === 'listening' || state === 'speaking';
  const talk = byId('talk');
  talk.disabled = closing;
  talk.classList.toggle('active', active);
  talk.querySelector('span').textContent = closing ? 'Beendet …' : state === 'connecting' ? 'Verbindung abbrechen' :
                                            active ? 'Gespräch beenden' : 'Gespräch starten';
  icon(talk, active ? 'stop' : 'mic');
  byId('mute').disabled = !connected || closing;
  byId('mute').setAttribute('aria-pressed', String(muted));
  const micLabel = muted ? 'Mikrofon einschalten' : 'Mikrofon stummschalten';
  byId('mute').setAttribute('aria-label', micLabel);
  byId('mute').title = micLabel;
  icon(byId('mute'), muted ? 'muted' : 'mic');
  byId('message').disabled = !connected || closing;
  byId('send').disabled = !connected || closing || sending || !byId('message').value.trim();
  byId('audition').disabled = active || samplePending;
  byId('cue').disabled = active;
  document.body.dataset.state = state;
  byId('state-label').textContent = stateLabels[state];
  gallery?.setCallActive(active);
}

function changeState(next) {
  if (!Object.hasOwn(stateLabels, next)) return;
  state = next;
  if (next === 'idle') {
    tickTimer();
    clearInterval(timerInterval);
    timerInterval = startedAt = null;
    closing = muted = false;
  } else if (next !== 'connecting' && startedAt == null) {
    startedAt = performance.now();
    timerInterval = setInterval(tickTimer, 500);
  }
  refreshControls();
}

const session = createSession({
  onState:changeState, onFace:setFrame, onLine:addLine, onCommand:addCommand, onError:showError,
  onMuted:flag => { muted = !!flag; refreshControls(); },
});

function clearHistory() {
  lines.forEach(row => row.remove());
  commands.forEach(row => row.remove());
  lines.clear();
  commands.clear();
  byId('conversation-empty').hidden = false;
  byId('commands-empty').hidden = false;
  byId('message').value = '';
  byId('timer').textContent = '00:00';
}

const hotspot = byId('hotspot');
function updateHotspotIndicator() {
  byId('wifi-off').hidden = hotspot.value !== 'disconnected';
  gallery?.setHotspotConnected(hotspot.value === 'connected');
}
hotspot.addEventListener('change', updateHotspotIndicator);
updateHotspotIndicator();

byId('talk').addEventListener('click', async () => {
  showError('');
  try {
    if (state === 'idle') {
      clearHistory();
      changeState('connecting');
      await session.start();
    } else {
      closing = true;
      refreshControls();
      await session.end();
    }
  } catch (error) {
    closing = false;
    if (state === 'connecting') changeState('idle');
    else refreshControls();
    showError(error);
  }
});

byId('mute').addEventListener('click', async () => {
  try { await session.setMuted(!muted); } catch (error) { showError(error); }
});

byId('message').addEventListener('input', refreshControls);
byId('composer').addEventListener('submit', async event => {
  event.preventDefault();
  const input = byId('message');
  const message = input.value.trim();
  if (!message || input.disabled || sending) return;
  sending = true;
  refreshControls();
  try {
    await session.sendText(message);
    if (input.value.trim() === message) input.value = '';
  } catch (error) {
    showError(error);
  } finally {
    sending = false;
    refreshControls();
  }
});

byId('audition').addEventListener('click', async () => {
  if (state !== 'idle' || samplePending) return;
  samplePending = true;
  refreshControls();
  showError('');
  try { await session.preview(byId('cue').value); } catch (error) { showError(error); }
  finally {
    setTimeout(() => { samplePending = false; refreshControls(); }, 500);
  }
});

function updateGallery() {
  const visible = selectedTab === 'emotes';
  if (visible && manifest && !gallery) {
    gallery = createGallery({
      root: byId('gallery'), manifest, cueForFace,
      play: clip => session.preview(clip, {updateFace: false}),
      endCall: () => session.end(),
    });
    gallery.setCallActive(state !== 'idle');
    updateHotspotIndicator();
  }
  gallery?.setVisible(visible);
}

const tabs = [...document.querySelectorAll('.lab-tabs [role="tab"]')];
function showTab() {
  const next = location.hash === '#emotes' ? 'emotes' : 'gespraech';
  if (next === selectedTab) return;
  if (selectedTab) session.cancelPreview();
  selectedTab = next;
  for (const tab of tabs) {
    const selected = tab.id === 'tab-' + next;
    tab.setAttribute('aria-selected', String(selected));
    tab.tabIndex = selected ? 0 : -1;
    byId(tab.getAttribute('aria-controls')).hidden = !selected;
  }
  byId('lab-description').textContent = next === 'emotes'
    ? 'Wähle ein Gesicht, um die Animation und den zugehörigen Roboterton zu testen.'
    : 'Sprich mit Clanki und teste seine Roboterbefehle in der Simulation.';
  updateGallery();
  if (next === 'gespraech') drawFace();
}

for (const tab of tabs) {
  tab.addEventListener('click', () => { location.hash = tab.id.slice(4); });
  tab.addEventListener('keydown', event => {
    const index = tabs.indexOf(tab);
    const destination = {ArrowRight: 1 - index, ArrowLeft: 1 - index, Home: 0, End: tabs.length - 1}[event.key];
    if (typeof destination !== 'number') return;
    event.preventDefault();
    tabs[destination].focus();
    tabs[destination].click();
  });
}
window.addEventListener('hashchange', showTab);
showTab();
refreshControls();
loadFace();
