import argparse
from dataclasses import dataclass
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import os
from pathlib import Path
import re
import shutil
from threading import Event, Thread

from .viewer import BoardViewer
from .viewer_address import VIEWER_BIND, VIEWER_CAPTURE_ROOT, VIEWER_PORT


LOG = logging.getLogger(__name__)
REQUEST_ID = re.compile(r'[0-9a-f]{12}')
WAITING = ('<!doctype html><meta charset="utf-8"><title>Cruzr S2 标定板</title>'
           '<h1>等待单拍结果</h1><p>采集完成后刷新本页。</p>').encode()


@dataclass(frozen=True)
class Page:
    request: str
    path: Path
    order: tuple[int, str]


class CapturePages:
    def __init__(self, root):
        self.root = root.resolve()
        self.current = None
        self.viewer = None

    def refresh(self):
        candidates = []
        for directory in self.root.iterdir():
            if not REQUEST_ID.fullmatch(directory.name) or directory.is_symlink():
                continue
            result_path = directory / 'result.json'
            if not result_path.is_symlink() and result_path.is_file():
                candidates.append((result_path.stat().st_mtime_ns, directory.name, result_path))
        for timestamp, request, result_path in sorted(candidates, reverse=True):
            order = (timestamp, request)
            if self.current is not None and order <= self.current.order:
                return
            try:
                result = json.loads(result_path.read_text(encoding='utf-8'))
            except (OSError, ValueError):
                continue
            if result.get('request_id') != request or result.get('status') not in {'OK', 'REJECTED'}:
                continue
            page = result_path.parent / 'view.html'
            if page.is_symlink():
                continue
            if not page.is_file():
                if self.viewer is None:
                    self.viewer = BoardViewer()
                page = self.viewer.export(result_path.parent, result)
            self.current = Page(request, page, order)
            LOG.info('Published capture %s', request)
            return

    def watch(self, stop, period):
        while not stop.is_set():
            try:
                self.refresh()
            except Exception:
                LOG.exception('Could not publish the latest capture')
            stop.wait(period)


class ViewerHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, pages, **kwargs):
        self.pages = pages
        super().__init__(*args, **kwargs)

    def send_page_headers(self, size, request=None):
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(size))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'unsafe-inline'; "
                         "style-src 'unsafe-inline'; img-src data:; connect-src 'none'; base-uri 'none'; "
                         "frame-ancestors 'none'; form-action 'none'")
        if request is not None:
            self.send_header('X-Board-Request-Id', request)
        self.end_headers()

    def send_view(self, body):
        if self.path.partition('?')[0] not in ('/', '/view.html'):
            self.send_error(404)
            return
        page = self.pages.current
        try:
            if page is None:
                self.send_page_headers(len(WAITING))
                if body:
                    self.wfile.write(WAITING)
                return
            with page.path.open('rb') as view:
                self.send_page_headers(os.fstat(view.fileno()).st_size, page.request)
                if body:
                    shutil.copyfileobj(view, self.wfile)
        except FileNotFoundError:
            self.send_error(404, 'Capture page not available')
        except (BrokenPipeError, ConnectionResetError):
            return

    def do_GET(self):
        self.send_view(body=True)

    def do_HEAD(self):
        self.send_view(body=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bind', default=VIEWER_BIND)
    parser.add_argument('--port', type=int, default=VIEWER_PORT)
    parser.add_argument('--capture-root', type=Path, default=VIEWER_CAPTURE_ROOT)
    args = parser.parse_args()
    if not args.capture_root.is_dir():
        parser.error(f'capture directory does not exist: {args.capture_root}')
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    pages = CapturePages(args.capture_root)
    stop = Event()
    with ThreadingHTTPServer((args.bind, args.port), partial(ViewerHandler, pages=pages)) as server:
        thread = Thread(target=pages.watch, args=(stop, 0.7), daemon=True)
        thread.start()
        LOG.info('Board viewer listening at http://%s:%s/', args.bind, server.server_port)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            thread.join(timeout=4)


if __name__ == '__main__':
    main()
