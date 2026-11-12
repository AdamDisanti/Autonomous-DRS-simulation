"""Satellite imagery for the pit-wall track map, cached on disk so the map also works offline.

Source: Esri World Imagery. The map must show ATTRIBUTION. Tiles are fetched only when the page
asks for one, then kept under results/map_tiles/ (gitignored). Open the map once while online
(e.g. the MoTeC replay) and the same area works at the track without internet.
"""
from __future__ import annotations

import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

URL = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
ATTRIBUTION = "Imagery © Esri, Maxar, Earthstar Geographics"
MAX_ZOOM = 19
RETRY_OFFLINE_S = 30.0  # after a network failure, serve cache only for this long (no hammering offline)


def _download(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "KR-active-aero-pitwall/1"})
    with urllib.request.urlopen(req, timeout=8) as r:
        return r.read()


class TileCache:
    def __init__(self, root: Path, url: str = URL, fetch=_download, clock=time.monotonic):
        self.root, self.url, self.fetch, self.clock = root, url, fetch, clock
        self._offline_until = 0.0

    def get(self, z: int, x: int, y: int) -> bytes | None:
        """JPEG/PNG bytes for one tile, or None (bad address, offline and not cached, server refused)."""
        if not (0 <= z <= MAX_ZOOM and 0 <= x < 2 ** z and 0 <= y < 2 ** z):
            return None
        path = self.root / str(z) / str(x) / f"{y}.jpg"
        if path.is_file():
            return path.read_bytes()
        if self.clock() < self._offline_until:
            return None
        try:
            data = self.fetch(self.url.format(z=z, x=x, y=y))
        except urllib.error.HTTPError:
            return None  # reachable, but no tile here
        except (OSError, ValueError):
            self._offline_until = self.clock() + RETRY_OFFLINE_S
            return None
        if not (data.startswith(b"\xff\xd8") or data.startswith(b"\x89PNG")):
            return None  # an error page, not an image
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(f"{path.name}.{threading.get_ident()}.tmp")  # server is threaded
        tmp.write_bytes(data)
        tmp.replace(path)
        return data
