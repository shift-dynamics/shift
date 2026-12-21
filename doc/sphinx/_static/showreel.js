/* Plays the videos of the about page in turn on the front page. Two stacked
 * video elements take turns, so that the next one loads while the current one
 * plays. A viewer who prefers reduced motion gets the first video, stopped,
 * with its controls. */
(function () {
  var clips = [
    {src: "_static/raptor.webm",
     caption: "A Ford F-150 Raptor R climbing the slickrock of Lion's Back " +
              "near Moab, Utah; the simulation runs many times faster than " +
              "real time (model by VTX, CC-BY-NC-SA-4.0)"},
    {src: "_static/polo_r_wrc.webm",
     caption: "A Volkswagen Polo R WRC on Glendora Mountain Road, its " +
              "sound synthesized from the simulation (model by " +
              "amogusstrikesback2, CC-BY-4.0)"},
    {src: "_static/rally_stage_dust.webm",
     caption: "A Volkswagen Polo R WRC sliding through the bends of a " +
              "gravel forest stage, raising dust (model by " +
              "amogusstrikesback2, CC-BY-4.0)"},
    {src: "_static/klann_walker.webm",
     caption: "A walker on eight Klann legs, driven by one controller"},
    {src: "_static/strandbeest.webm",
     caption: "A Strandbeest on twelve Jansen legs walking along a beach, " +
              "driven by one crankshaft"},
    {src: "_static/bricard.webm",
     caption: "Bricard's mechanism, a paradoxical linkage"},
    {src: "_static/ratchet.webm",
     caption: "A ratchet whose pawls and teeth make contact on the exact " +
              "surfaces of their STEP parts"},
    {src: "_static/slider_crank_flexible_rod.webm",
     caption: "A slider-crank whose connecting rod is a flexible body " +
              "made from its STEP solid, colored by its stress"},
    {src: "_static/delta_robot.webm",
     caption: "A delta robot with flexible arms and rods, the bending " +
              "drawn magnified, at half speed"},
    {src: "_static/rope_over_pipe.webm",
     caption: "A damped rubber rope of ANCF cable elements draped over " +
              "a pipe"},
    {src: "_static/m1a2.webm",
     caption: "An M1A2 tank on two tracks of 78 links (model by " +
              "coderslava402, CC-BY-4.0)"},
    {src: "_static/excavator_drive.webm",
     caption: "A tracked excavator driving over soft sand, its tracks " +
              "leaving ruts in the soil"},
    {src: "_static/boulder_impact.webm",
     caption: "A 320 kg boulder striking dry sand at 20 m/s and skipping " +
              "off it, at half speed"},
    {src: "_static/asteroid_impact_section.webm",
     caption: "A probe striking a bed of 93,742 rocks like the regolith of " +
              "the asteroid Bennu, in section, simulated on the GPU"},
    {src: "_static/asteroid_impact_speed.webm",
     caption: "The same impact, the rocks colored by their speed"},
    {src: "_static/gravity_cloud.webm",
     caption: "A cloud of 100,000 rocks drawn together by their own " +
              "gravity, simulated on the GPU"}
  ];

  var figure = document.querySelector(".showreel");
  var videos = figure.querySelectorAll("video");
  var caption = figure.querySelector("figcaption");
  var current = 0;
  var index = 0;

  function Show(i) {
    caption.textContent = clips[i].caption;
  }

  if (window.matchMedia("(prefers-reduced-motion: reduce)").matches) {
    videos[0].removeAttribute("autoplay");
    videos[0].pause();
    videos[0].controls = true;
    videos[1].remove();
    figure.classList.add("still");
    Show(0);
    return;
  }

  function LoadNext() {
    videos[1 - current].src = clips[(index + 1) % clips.length].src;
    videos[1 - current].load();
  }

  /* the clip after the next one goes into the element that has just ended
   * only once it has faded out: while it fades, it must keep the last frame
   * of its own clip, not show the first frame of a later one */
  function LoadNextWhenHidden(video) {
    var loaded = false;
    function Load() {
      if (loaded) {
        return;
      }
      loaded = true;
      video.removeEventListener("transitionend", Load);
      LoadNext();
    }
    video.addEventListener("transitionend", Load);
    /* in case the fade ends without the event (a hidden tab, no transition) */
    window.setTimeout(Load, 1000);
  }

  function Advance() {
    var next = videos[1 - current];
    var ended = videos[current];
    index = (index + 1) % clips.length;
    next.currentTime = 0;
    next.play();
    next.classList.add("playing");
    ended.classList.remove("playing");
    current = 1 - current;
    Show(index);
    LoadNextWhenHidden(ended);
  }

  videos.forEach(function (video) {
    video.addEventListener("ended", function () {
      if (video === videos[current]) {
        Advance();
      }
    });
    video.addEventListener("error", function () {
      if (video === videos[current]) {
        Advance();
      }
    });
  });

  /* the attribute would also start this element on each clip it preloads */
  videos[0].removeAttribute("autoplay");
  videos[0].play();
  videos[0].classList.add("playing");
  Show(0);
  LoadNext();
})();
