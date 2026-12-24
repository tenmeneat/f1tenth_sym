"""Tornado HTTP/WebSocket side. Knows nothing about ROS."""
import json
import os
from urllib.parse import urlparse

import tornado.ioloop
import tornado.iostream
import tornado.locks
import tornado.web
import tornado.websocket

LOCAL_HOSTS = {'localhost', '127.0.0.1', '::1'}
MAX_MESSAGE = 64 * 1024
INTERNAL = ('overlays', 'disconnect')  # Hub -> node only, never accepted from a client


class Hub:
    """Fans messages out to clients. Every method runs on the tornado thread.

    Messages are keyed and only the newest per key waits for a client, so a slow
    browser skips frames instead of lagging further and further behind.
    """

    def __init__(self, on_command):
        self.on_command = on_command
        self.clients = set()
        self.sticky = {}  # key -> text, replayed to clients that connect later
        self.map_png = None

    def publish(self, key, text, sticky=True):
        if sticky:
            self.sticky[key] = text
        for c in self.clients:
            if self.wants(c, key):
                c.post(key, text)

    def forget(self, key):
        self.sticky.pop(key, None)

    def reply(self, client_id, text):
        for c in self.clients:
            if id(c) == client_id:
                c.post('error', text)

    def set_map(self, png, text):
        self.map_png = png
        self.publish('map', text)

    @staticmethod
    def wants(client, key):
        return not key.startswith('overlay:') or key[len('overlay:'):] in client.topics

    def add(self, client):
        self.clients.add(client)
        for key, text in self.sticky.items():
            if self.wants(client, key):
                client.post(key, text)

    def remove(self, client):
        self.clients.discard(client)
        self.sync_topics()
        self.on_command({'type': 'disconnect', 'client': id(client)})

    def sync_topics(self):
        topics = set().union(*(c.topics for c in self.clients)) if self.clients else set()
        self.on_command({'type': 'overlays', 'topics': topics})

    def handle(self, client, msg):
        kind = msg.get('type')
        if kind in ('subscribe', 'unsubscribe'):
            topic = msg.get('topic')
            if not isinstance(topic, str):
                raise ValueError("'topic' must be a string")
            if kind == 'subscribe':
                client.topics.add(topic)
                cached = self.sticky.get('overlay:' + topic)
                if cached:
                    client.post('overlay:' + topic, cached)
            else:
                client.topics.discard(topic)
            self.sync_topics()
        else:
            if kind in INTERNAL:
                raise ValueError(f'unknown type {kind!r}')
            self.on_command({**msg, 'client': id(client)})


class Socket(tornado.websocket.WebSocketHandler):

    def initialize(self, hub):
        self.hub = hub
        self.topics = set()
        self.box = {}
        self.ready = tornado.locks.Event()
        self.closed = False

    def check_origin(self, origin):
        # Same host, or a dev server (e.g. Vite) on this machine.
        return super().check_origin(origin) or urlparse(origin).hostname in LOCAL_HOSTS

    def open(self):
        self.set_nodelay(True)
        self.hub.add(self)
        tornado.ioloop.IOLoop.current().spawn_callback(self._writer)

    def post(self, key, text):
        self.box[key] = text
        self.ready.set()

    async def _writer(self):
        try:
            while not self.closed:
                await self.ready.wait()
                self.ready.clear()
                box, self.box = self.box, {}
                for text in box.values():
                    await self.write_message(text)
        except (tornado.websocket.WebSocketClosedError, tornado.iostream.StreamClosedError):
            pass

    def on_message(self, message):
        try:
            msg = json.loads(message)
            if not isinstance(msg, dict):
                raise ValueError('message must be a JSON object')
            self.hub.handle(self, msg)
        except (ValueError, RecursionError) as e:
            self.post('error', json.dumps({'type': 'error', 'message': str(e)}))

    def on_close(self):
        self.hub.remove(self)
        self.closed = True
        self.ready.set()


class MapImage(tornado.web.RequestHandler):

    def initialize(self, hub):
        self.hub = hub

    def get(self):
        # Lets a GUI dev server on another port read the pixels into a canvas/texture.
        self.set_header('Access-Control-Allow-Origin', '*')
        if self.hub.map_png is None:
            raise tornado.web.HTTPError(404, reason='No map received yet')
        self.set_header('Content-Type', 'image/png')
        self.set_header('Cache-Control', 'no-cache')
        self.finish(self.hub.map_png)


class NoGui(tornado.web.RequestHandler):

    def get(self):
        self.set_header('Content-Type', 'text/plain; charset=utf-8')
        self.finish('f1tenth_web_bridge is running. WebSocket: /ws, map: /api/map.png\n'
                    'No GUI installed: put index.html in web/ or set web_dir. See docs/PROTOCOL.md\n')


def make_app(hub, web_dir):
    routes = [('/ws', Socket, {'hub': hub}), ('/api/map.png', MapImage, {'hub': hub})]
    if os.path.isfile(os.path.join(web_dir, 'index.html')):
        routes.append(('/(.*)', tornado.web.StaticFileHandler,
                       {'path': web_dir, 'default_filename': 'index.html'}))
    else:
        routes.append(('/', NoGui))
    return tornado.web.Application(routes, websocket_ping_interval=10,
                                   websocket_max_message_size=MAX_MESSAGE)
