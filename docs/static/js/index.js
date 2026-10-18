// Respect the reduced-motion preference: stop autoplaying videos and give
// the viewer controls so they can start them on demand.
document.addEventListener('DOMContentLoaded', function () {
  var query = window.matchMedia('(prefers-reduced-motion: reduce)');
  if (!query.matches) {
    return;
  }
  document.querySelectorAll('video[autoplay]').forEach(function (video) {
    video.removeAttribute('autoplay');
    video.pause();
    video.controls = true;
  });
});
