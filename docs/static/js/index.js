// Mark the document as JS-enabled so the fade-in CSS gates on this and
// elements stay visible if the script never loads.
document.documentElement.classList.add('js');

// Respect the reduced-motion preference: stop autoplaying videos and give
// the viewer controls so they can start them on demand.
document.addEventListener('DOMContentLoaded', function () {
  var reduceMotion =
    window.matchMedia('(prefers-reduced-motion: reduce)').matches;

  if (reduceMotion) {
    document.querySelectorAll('video[autoplay]').forEach(function (video) {
      video.removeAttribute('autoplay');
      video.pause();
      video.controls = true;
    });
    return;
  }

  // Fade sections in as they scroll into view.
  var targets = document.querySelectorAll('.fade-in');
  if (!('IntersectionObserver' in window)) {
    targets.forEach(function (el) { el.classList.add('visible'); });
    return;
  }
  var observer = new IntersectionObserver(function (entries) {
    entries.forEach(function (entry) {
      if (entry.isIntersecting) {
        entry.target.classList.add('visible');
        observer.unobserve(entry.target);
      }
    });
  }, { threshold: 0, rootMargin: '0px 0px -60px 0px' });
  targets.forEach(function (el) { observer.observe(el); });
});
