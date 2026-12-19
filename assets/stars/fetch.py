"""Downloads a file once into a cache, checked by its SHA-256 hash, and
gunzips it, for the star catalog (assets/stars/meson.build).

usage: fetch.py download URL SHA256 CACHED
       fetch.py gunzip CACHED OUTPUT

download leaves a cached file whose hash matches as it is (exit 0), else
downloads it (exit 0), and exits 1 with a message if it can't.
"""

import gzip
import hashlib
import os
import shutil
import sys
import urllib.request


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def download(url, expected, cached):
    if os.path.exists(cached) and sha256(cached) == expected:
        return 0
    os.makedirs(os.path.dirname(cached), exist_ok=True)
    partial = cached + '.part'
    try:
        request = urllib.request.Request(url, headers={'User-Agent': 'meson'})
        with urllib.request.urlopen(request, timeout=60) as r, \
                open(partial, 'wb') as f:
            shutil.copyfileobj(r, f)
    except OSError as e:
        print(f'cannot download {url}: {e}', file=sys.stderr)
        return 1
    actual = sha256(partial)
    if actual != expected:
        os.remove(partial)
        print(f'{url}: SHA-256 {actual}, expected {expected}', file=sys.stderr)
        return 1
    os.replace(partial, cached)
    return 0


def gunzip(cached, output):
    with gzip.open(cached, 'rb') as f, open(output, 'wb') as out:
        shutil.copyfileobj(f, out)
    return 0


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == 'download':
        sys.exit(download(*sys.argv[2:]))
    if len(sys.argv) == 4 and sys.argv[1] == 'gunzip':
        sys.exit(gunzip(*sys.argv[2:]))
    print(__doc__, file=sys.stderr)
    sys.exit(2)
