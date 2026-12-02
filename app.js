'use strict';
const toast = document.querySelector('#copy-status');
let toastTimer;
function message(text) {
  if (!toast) return;
  toast.textContent = text; toast.classList.add('visible');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => toast.classList.remove('visible'), 2400);
}
document.querySelectorAll('[data-copy]').forEach(button => button.addEventListener('click', async () => {
  const text = document.getElementById(button.dataset.copy).textContent;
  try {
    if (navigator.clipboard && window.isSecureContext) await navigator.clipboard.writeText(text);
    else {
      const area = document.createElement('textarea');
      area.value = text; area.style.position = 'fixed'; area.style.opacity = '0';
      document.body.append(area); area.select();
      const success = document.execCommand('copy'); area.remove();
      if (!success) throw new Error('Clipboard unavailable');
    }
    message('Copied to clipboard');
  } catch { message('Select the citation to copy it.'); }
}));

// Load recordings on demand and keep only one video playing at a time.
const videos = [...document.querySelectorAll('.player-shell video')];
function showPoster(video) {
  video.controls = false;
  const button = video.parentElement.querySelector('.video-start');
  button.hidden = false;
  button.setAttribute('aria-label', 'Play ' + video.getAttribute('aria-label'));
}
videos.forEach(video => {
  const button = video.parentElement.querySelector('.video-start');
  showPoster(video);
  button.addEventListener('click', async () => {
    button.hidden = true; video.controls = true;
    try { await video.play(); }
    catch { showPoster(video); message('The video could not start. Please try again.'); }
  });
  video.addEventListener('play', () => { button.hidden = true; video.controls = true; });
  video.addEventListener('ended', () => showPoster(video));
});
videos.forEach(video => video.addEventListener('play', () => {
  videos.forEach(other => { if (other !== video) other.pause(); });
}));
if ('IntersectionObserver' in window) {
  const observer = new IntersectionObserver(entries => {
    entries.forEach(({target, isIntersecting}) => { if (!isIntersecting) target.pause(); });
  }, {threshold: 0});
  videos.forEach(video => observer.observe(video));
}
document.addEventListener('visibilitychange', () => {
  if (document.hidden) videos.forEach(video => video.pause());
});

fetch('assets/data/media.json').then(response => {
  if (!response.ok) throw new Error('Media index unavailable');
  return response.json();
}).then(items => {
  const media = new Map(items.map(item => [item.id, item]));
  document.querySelectorAll('[data-gallery]').forEach(gallery => {
    const video = gallery.querySelector('video');
    const buttons = [...gallery.querySelectorAll('[data-media-id]')];
    buttons.forEach(button => button.addEventListener('click', () => {
      if (button.getAttribute('aria-pressed') === 'true') return;
      const item = media.get(button.dataset.mediaId);
      if (!item) return;
      video.pause(); video.poster = item.poster;
      video.setAttribute('aria-label', item.title);
      video.querySelector('source').src = item.src;
      video.querySelector('a').href = item.src;
      video.load();
      showPoster(video);
      buttons.forEach(other => other.setAttribute('aria-pressed', String(other === button)));
      gallery.querySelector('[data-media-caption]').textContent = item.description;
      gallery.querySelector('[data-media-download]').href = item.src;
      const order = gallery.querySelector('.panel-order');
      order.replaceChildren(...item.panel_order.map(name => {
        const span = document.createElement('span'); span.textContent = name; return span;
      }));
      order.hidden = item.panel_order.length === 0;
    }));
  });
}).catch(() => {
  document.querySelectorAll('[data-gallery]').forEach(gallery => {
    const warning = document.createElement('p'); warning.className = 'section-note';
    warning.textContent = 'Scene selection is unavailable. Reload the page to try again.';
    gallery.append(warning);
  });
});

// The silent opening film has separate controls from the research recordings.
// Keep the poster for reduced motion until the visitor explicitly starts it.
const hero = document.querySelector('#hero-video');
const heroToggle = document.querySelector('#hero-toggle');
if (hero && heroToggle) {
  const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
  let requested = !reducedMotion.matches;
  let visible = true;
  let loadStarted = false;
  const label = () => {
    heroToggle.textContent = hero.paused ? 'Play background' : 'Pause background';
    heroToggle.setAttribute('aria-pressed', String(!hero.paused));
  };
  async function syncHero() {
    if (!requested || !visible || document.hidden || videos.some(v => !v.paused)) {
      hero.pause(); return;
    }
    if (!loadStarted) {
      const source = hero.querySelector('source');
      source.src = source.dataset.src;
      hero.muted = true;
      hero.load();
      loadStarted = true;
    }
    try { await hero.play(); } catch { label(); }
  }
  heroToggle.hidden = false;
  heroToggle.addEventListener('click', () => {
    requested = hero.paused;
    syncHero();
  });
  hero.addEventListener('play', label);
  hero.addEventListener('pause', label);
  reducedMotion.addEventListener('change', () => {
    requested = !reducedMotion.matches;
    syncHero();
  });
  if ('IntersectionObserver' in window) {
    new IntersectionObserver(entries => {
      visible = entries[0].isIntersecting && entries[0].intersectionRatio >= 0.1;
      syncHero();
    }, {threshold: 0.1}).observe(hero);
  }
  document.addEventListener('visibilitychange', syncHero);
  videos.forEach(video => {
    video.addEventListener('play', () => hero.pause());
    video.addEventListener('pause', syncHero);
  });
  syncHero();
}
