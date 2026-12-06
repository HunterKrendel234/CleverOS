# Clover nginx site

Install `clover.conf` as `/etc/nginx/sites-available/clover`, enable it in
`sites-enabled`, and remove the distro default site. The image builder installs
the offline dashboard from `ws/src/clover_web/www`
to `/var/www/clover` and fetches the GitBook Markdown directly from the upstream
Clover `v0.25` tag. `image_builder/build_docs.py` renders those files as static
HTML under `/var/www/clover/docs`; the build never reads the gitignored
`reference/` tree.

The site proxies `/api/` to the local aiohttp backend, `/stream/` to
`web_video_server`, and `/terminal/` to ttyd. The API and terminal websocket
upgrade headers are included in their proxy locations.
