(() => {
  const $ = (selector) => document.querySelector(selector);
  const all = (selector) => [...document.querySelectorAll(selector)];
  const reduced = matchMedia("(prefers-reduced-motion: reduce)");
  const menu = $("#menu");
  const nav = $("#navigation");
  function setMenu(open) {
    menu.setAttribute("aria-expanded", String(open));
    nav.classList.toggle("open", open);
  }
  menu.addEventListener("click", () => setMenu(!nav.classList.contains("open")));
  document.addEventListener("click", (event) => {
    if (!menu.contains(event.target)) setMenu(false);
  });
  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && nav.classList.contains("open")) {
      setMenu(false);
      menu.focus();
    }
  });
  const links = all("#navigation a");
  const sections = links.map(link => $(link.hash).closest("section"));
  function trackSection() {
    const active = sections.filter(section => section.getBoundingClientRect().top < 150).length - 1;
    links.forEach((link, i) => {
      if (active === i) link.setAttribute("aria-current", "location");
      else link.removeAttribute("aria-current");
    });
  }
  window.addEventListener("scroll", trackSection, { passive: true });
  trackSection();

  const movie = $("#overview-player");
  const chapters = all(".chapters button");
  const player = movie.parentElement;
  player.classList.add("ready");
  movie.controls = false;
  function playOverview(start) {
    player.classList.remove("ready");
    movie.controls = true;
    if (start !== undefined) movie.currentTime = start;
    movie.play().catch(() => { /* Native controls remain available. */ });
  }
  $(".watch").addEventListener("click", () => playOverview(0));
  movie.addEventListener("click", () => { if (!movie.controls) playOverview(0); });
  chapters.forEach(button => button.addEventListener("click", () => playOverview(+button.dataset.start)));
  function highlightChapter() {
    const index = chapters.filter(b => +b.dataset.start <= movie.currentTime).length - 1;
    chapters.forEach((button, i) => {
      if (i === index) button.setAttribute("aria-current", "true");
      else button.removeAttribute("aria-current");
    });
  }
  movie.addEventListener("timeupdate", highlightChapter);
  movie.addEventListener("seeking", highlightChapter);
  highlightChapter();

  const captures = all(".captures button");
  captures.forEach(button => button.addEventListener("click", () => {
    const frame = button.querySelector("img");
    captures.forEach(item => item.setAttribute("aria-pressed", String(item === button)));
    $("#capture-image").src = frame.src;
    $("#capture-image").alt = frame.alt;
    $("#capture-name").textContent = button.querySelector("b").textContent;
  }));

  const views = all("[data-view]");
  views.forEach(button => button.addEventListener("click", () => {
    views.forEach(view => view.setAttribute("aria-pressed", String(view === button)));
    $("#object-grid").classList.toggle("real", button.dataset.view === "real");
  }));

  // Decode matching RGB and depth frames onto one timeline. Browsers without
  // WebCodecs keep the two original animated WebP recordings.
  async function interaction() {
    const images = all(".motion-pair img");
    if (!("ImageDecoder" in window) || !await ImageDecoder.isTypeSupported("image/webp")) return;
    const tracks = await Promise.all(images.map(async img => {
      const response = await fetch(img.dataset.recording || img.getAttribute("src"));
      const decoder = new ImageDecoder({ data: await response.arrayBuffer(), type: "image/webp" });
      await decoder.tracks.ready;
      const count = decoder.tracks.selectedTrack.frameCount;
      const frames = [];
      for (let i = 0; i < count; i++) {
        const {image} = await decoder.decode({frameIndex:i});
        frames.push(image);
      }
      decoder.close();
      const canvas = document.createElement("canvas");
      canvas.width = frames[0].displayWidth;
      canvas.height = frames[0].displayHeight;
      canvas.setAttribute("role", "img");
      canvas.setAttribute("aria-label", img.alt);
      return {canvas,frames};
    }));
    const count = tracks[0].frames.length;
    if (count < 2 || tracks[1].frames.length !== count) return;
    const bar = $(".scrub");
    const input = bar.querySelector("input");
    const toggle = $("#play-motion");
    const status = bar.querySelector("output");
    input.max = count;
    let playing = !reduced.matches, visible = false, timer;
    const step = (tracks[0].frames[0].duration || 225000) / 1000;
    function show(index) {
      tracks.forEach(({canvas,frames}) => canvas.getContext("2d").drawImage(frames[index], 0, 0));
      input.value = index + 1;
      status.textContent = String(index + 1).padStart(2, "0") + " / " + count;
    }
    function update() {
      clearInterval(timer);
      toggle.textContent = playing ? "Pause" : "Play";
      if (playing && visible && !document.hidden)
        timer = setInterval(() => show(Number(input.value) % count), step);
    }
    input.addEventListener("input", () => { playing = false; update(); show(+input.value - 1); });
    toggle.addEventListener("click", () => { playing = !playing; update(); });
    document.addEventListener("visibilitychange", update);
    new IntersectionObserver(([entry]) => { visible = entry.isIntersecting; update(); }).observe($("#motion"));
    show(0);
    tracks.forEach(({canvas}, i) => images[i].replaceWith(canvas));
    bar.hidden = false;
    update();
  }
  if ("IntersectionObserver" in window) {
    const observer = new IntersectionObserver(([entry]) => {
      if (!entry.isIntersecting) return;
      observer.disconnect();
      interaction().catch(() => {}); // Original images remain visible on failure.
    }, {rootMargin:"500px"});
    observer.observe($("#motion"));
  }

  // Pre-rendered frames of the project's Cabinet 17 mesh, in a 5 by 5 sheet.
  const drawer = $(".drawer");
  const control = $("#drawer-control");
  const sheet = new Image();
  function position() {
    const i = +control.value;
    const value = Math.round(i / 24 * 100) + "%";
    $(".demo output").textContent = value;
    control.setAttribute("aria-valuetext", value + " open");
    if (drawer.classList.contains("loaded"))
      drawer.style.backgroundPosition = (i % 5 * 25) + "% " + Math.floor(i / 5) * 25 + "%";
  }
  sheet.onload = () => {
    drawer.style.backgroundImage = "url(" + sheet.src + ")";
    drawer.classList.add("loaded");
    position();
  };
  sheet.src = "assets/project/drawer.webp";
  control.addEventListener("input", position);
})();
