# Clover nginx site

Install `clover.conf` as `/etc/nginx/sites-available/clover`, enable it in
`sites-enabled`, and remove the distro default site. The workspace install
places the offline dashboard at the configured root. Install the static GitBook
copy from `reference/clover/docs` at `/usr/share/clover/docs` for `/docs/`.

The site proxies `/api/` to the local aiohttp backend, `/stream/` to
`web_video_server`, and `/terminal/` to ttyd. The API and terminal websocket
upgrade headers are included in their proxy locations.
