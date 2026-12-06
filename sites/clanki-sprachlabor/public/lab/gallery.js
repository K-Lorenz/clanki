// Descriptions follow the pitch and rhythm of the generated Clanki WAVs.
const soundNames = {
  wake: 'Aufwachsignal', curious: 'Fragendes Zirpen', happy: 'Drei helle Töne',
  excited: 'Vier schnelle Töne', confused: 'Fallend und steigend',
  disappointed: 'Zwei fallende Töne', worried: 'Drei zögernde Töne',
  surprised: 'Hoher Tonsprung', sleepy: 'Leises Absinken', stopped: 'Kurzer Doppelton',
  offering: 'Heller Übergabeton', picking: 'Kurzer Greifton',
};

function element(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

function icon(name) {
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('class', 'icon');
  svg.setAttribute('aria-hidden', 'true');
  const use = document.createElementNS(svg.namespaceURI, 'use');
  use.setAttribute('href', location.pathname + location.search + '#i-' + name);
  svg.append(use);
  return svg;
}

export function createGallery({root, manifest, cueForFace, play, endCall}) {
  const {clips, columns, fps, size} = manifest;
  const cards = new Map();
  const rows = new Map();
  const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
  let selected = Object.hasOwn(clips, 'happy') ? 'happy' : Object.keys(clips)[0];
  let visible = true;
  let inCall = false;
  let timer;
  let started;
  let lastFrame;

  const hero = element('section', 'gallery-player');
  hero.setAttribute('aria-label', 'Emote-Vorschau');
  const screen = element('div', 'gallery-screen');
  const face = element('div', 'gallery-atlas gallery-face');
  face.setAttribute('role', 'img');
  const wifi = element('img', 'gallery-wifi');
  wifi.src = new URL('./wifi-off.png', import.meta.url);
  wifi.alt = 'Hotspot getrennt';
  wifi.hidden = true;
  const viewport = element('div', 'gallery-viewport');
  viewport.append(face, wifi);
  screen.append(viewport);
  const info = element('div', 'gallery-info');
  const category = element('p', 'gallery-category');
  const name = element('h2', 'gallery-name');
  const sound = element('p', 'gallery-sound');
  const soundText = element('span');
  sound.append(icon('wave'), soundText);
  const replay = element('button', 'gallery-replay');
  replay.type = 'button';
  replay.append(icon('play'), 'Erneut abspielen');
  info.append(category, name, sound, replay);
  hero.append(screen, info);

  const note = element('div', 'gallery-call-note');
  note.append('Gespräch läuft. Die Emote-Vorschau ist stumm.');
  if (endCall) {
    const hangup = element('button', 'gallery-hangup', 'Gespräch beenden');
    hangup.type = 'button';
    hangup.addEventListener('click', endCall);
    note.append(hangup);
  }
  note.hidden = true;
  const error = element('p', 'gallery-error');
  error.setAttribute('role', 'alert');
  error.hidden = true;

  function soundName(key) {
    const cue = cueForFace(key);
    return cue ? soundNames[cue] || cue : 'Ohne Ton';
  }

  function showFrame(node, key, frame) {
    const horizontal = columns > 1 ? 100 * (frame % columns) / (columns - 1) : 0;
    const height = rows.get(key);
    const vertical = height > 1 ? 100 * Math.floor(frame / columns) / (height - 1) : 0;
    node.style.backgroundPosition = horizontal + '% ' + vertical + '%';
  }

  function showAtlas(node, key) {
    const url = new URL('./faces/' + encodeURIComponent(key) + '.png', import.meta.url);
    node.style.backgroundImage = 'url("' + url.href + '")';
    node.style.backgroundSize = columns * 100 + '% ' + rows.get(key) * 100 + '%';
    showFrame(node, key, clips[key].frames[0]);
  }

  for (const [key, clip] of Object.entries(clips)) {
    rows.set(key, 1 + Math.floor(Math.max(...clip.frames) / columns));
  }

  function group(type, title) {
    const section = element('section', 'gallery-group');
    section.append(element('h2', 'gallery-group-title', title));
    const grid = element('div', 'gallery-grid');
    section.append(grid);
    for (const [key, clip] of Object.entries(clips)) {
      if (clip.group !== type) continue;
      const card = element('button', 'gallery-card');
      card.type = 'button';
      card.dataset.clip = key;
      card.setAttribute('aria-pressed', 'false');
      const thumb = element('span', 'gallery-atlas gallery-thumb');
      thumb.setAttribute('aria-hidden', 'true');
      showAtlas(thumb, key);
      const label = element('span', 'gallery-card-label', clip.label);
      const caption = element('span', 'gallery-card-sound');
      if (cueForFace(key)) caption.append(icon('wave'));
      caption.append(soundName(key));
      card.append(thumb, label, caption);
      card.addEventListener('click', () => select(key, true));
      grid.append(card);
      cards.set(key, {card, thumb});
    }
    return section;
  }
  root.style.setProperty('--emote-aspect', size[0] + ' / ' + size[1]);
  root.replaceChildren(hero, note, error, group('emotion', 'Emotionen'), group('movement', 'Bewegungen'));

  function tick() {
    const clip = clips[selected];
    const position = reducedMotion.matches ? 0 : Math.floor((performance.now() - started) * fps / 1000);
    const frame = clip.frames[position % clip.frames.length];
    if (frame === lastFrame) return;
    showFrame(face, selected, frame);
    showFrame(cards.get(selected).thumb, selected, frame);
    lastFrame = frame;
  }

  function refreshTimer() {
    clearInterval(timer);
    if (!visible || document.hidden) return;
    tick();
    if (!reducedMotion.matches) timer = setInterval(tick, 1000 / fps);
  }

  function select(key, audition) {
    const previous = cards.get(selected);
    previous.card.setAttribute('aria-pressed', 'false');
    showFrame(previous.thumb, selected, clips[selected].frames[0]);
    selected = key;
    cards.get(key).card.setAttribute('aria-pressed', 'true');
    const clip = clips[key];
    category.textContent = clip.group === 'movement' ? 'Bewegung' : 'Emotion';
    name.textContent = clip.label;
    face.setAttribute('aria-label', 'Clankis Gesicht – ' + clip.label);
    soundText.textContent = cueForFace(key) ? 'Roboterton · ' + soundName(key) : 'Ohne Ton';
    showAtlas(face, key);
    started = performance.now();
    lastFrame = undefined;
    refreshTimer();
    error.hidden = true;
    if (audition && !inCall) {
      Promise.resolve(play(key)).catch(() => {
        error.textContent = 'Der Roboterton konnte nicht abgespielt werden.';
        error.hidden = false;
      });
    }
  }

  replay.addEventListener('click', () => select(selected, true));
  reducedMotion.addEventListener('change', refreshTimer);
  document.addEventListener('visibilitychange', refreshTimer);
  select(selected, false);

  return {
    setVisible(value) { visible = Boolean(value); refreshTimer(); },
    setHotspotConnected(value) { wifi.hidden = value !== false; },
    setCallActive(value) { inCall = Boolean(value); note.hidden = !inCall; },
  };
}
