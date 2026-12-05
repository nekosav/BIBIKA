import asyncio
import logging
import os
import threading
import time
from fractions import Fraction

import numpy as np
from aiohttp import ClientSession, ClientTimeout, web
from aiortc import (
    RTCConfiguration, RTCPeerConnection, RTCRtpSender,
    RTCSessionDescription, VideoStreamTrack,
)
from av import VideoFrame

logging.basicConfig(level=logging.INFO)
log = logging.getLogger('video_manager')
WIDTH, HEIGHT, FPS = 640, 360, 20
DISPATCH = os.getenv('DISPATCH_URL', 'http://127.0.0.1:8001').rstrip('/')


class Camera:
    def __init__(self):
        self.sensor = None
        self.client = None
        self.lock = threading.Lock()
        self.latest = None
        self.count = 0

    def start(self, actor_id):
        import carla  # synthetic mode does not require CARLA
        self.client = carla.Client(
            os.getenv('CARLA_HOST', '127.0.0.1'), int(os.getenv('CARLA_PORT', '2000')),
        )
        self.client.set_timeout(5.0)
        world = self.client.get_world()
        vehicle = world.get_actor(actor_id)
        if vehicle is None or not vehicle.type_id.startswith('vehicle.'):
            raise ValueError(f'No vehicle with actor_id={actor_id}')
        bp = world.get_blueprint_library().find('sensor.camera.rgb')
        attributes = {'image_size_x': WIDTH, 'image_size_y': HEIGHT, 'fov': 90, 'sensor_tick': 1 / FPS}
        for name, value in attributes.items():
            bp.set_attribute(name, str(value))
        self.sensor = world.spawn_actor(
            bp, carla.Transform(carla.Location(x=1.5, z=1.7)),
            attach_to=vehicle, attachment_type=carla.AttachmentType.Rigid,
        )
        self.sensor.listen(self.on_image)

    def on_image(self, image):
        with self.lock:
            self.latest = (bytes(image.raw_data), image.height, image.width)
            self.count += 1

    def stop(self):
        if self.sensor is not None:
            try:
                self.sensor.stop()
            finally:
                try:
                    self.sensor.destroy()
                finally:
                    self.sensor = None


class CameraTrack(VideoStreamTrack):
    def __init__(self, camera, synthetic):
        super().__init__()
        self.camera, self.synthetic = camera, synthetic
        self.index = 0
        self.deadline = None

    async def recv(self):
        now = time.monotonic()
        self.deadline = now if self.deadline is None else max(now, self.deadline + 1/FPS)
        await asyncio.sleep(max(0, self.deadline - now))
        if self.synthetic:
            arr = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
            arr[:, :, 1] = 45
            x = (self.index * 8) % (WIDTH - 80)
            arr[90:270, x:x+80] = (230, 160, 30)
            frame = VideoFrame.from_ndarray(arr, format='rgb24')
        else:
            with self.camera.lock:
                latest = self.camera.latest
            if latest is None:
                frame = VideoFrame.from_ndarray(np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8), format='rgb24')
            else:
                raw, h, w = latest
                frame = VideoFrame.from_ndarray(np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 4), format='bgra')
        frame.pts = self.index * (90000 // FPS)
        frame.time_base = Fraction(1, 90000)
        self.index += 1
        return frame


class Manager:
    def __init__(self):
        self.lock = asyncio.Lock()
        self.pc = self.camera = self.track = None
        self.actor_id = None

    async def stop(self):
        pc, camera, track = self.pc, self.camera, self.track
        self.pc = self.camera = self.track = self.actor_id = None
        if track:
            track.stop()
        try:
            if pc:
                await pc.close()
        finally:
            if camera:
                try:
                    await asyncio.to_thread(camera.stop)
                except Exception:
                    log.exception('Camera cleanup failed')

    async def start(self, actor_id, synthetic):
        if (self.pc and self.pc.connectionState in ('new', 'connecting', 'connected')
                and self.actor_id == actor_id and self.track.synthetic == synthetic):
            return
        await self.stop()
        self.camera = None if synthetic else Camera()
        self.actor_id = actor_id
        try:
            if self.camera is not None:
                opening = asyncio.create_task(asyncio.to_thread(self.camera.start, actor_id))
                try:
                    await asyncio.shield(opening)
                except asyncio.CancelledError:
                    # The CARLA call may still create a sensor after request cancellation.
                    await asyncio.gather(opening, return_exceptions=True)
                    raise
            self.track = CameraTrack(self.camera, synthetic)
            pc = self.pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
            transceiver = pc.addTransceiver(self.track, direction='sendonly')
            transceiver.setCodecPreferences([
                codec for codec in RTCRtpSender.getCapabilities('video').codecs
                if codec.mimeType.lower() == 'video/vp8'
            ])

            @pc.on('connectionstatechange')
            async def changed():
                log.info('WebRTC: %s', pc.connectionState)
                if pc.connectionState in ('failed', 'closed'):
                    async with self.lock:
                        if self.pc is pc:
                            await self.stop()

            await pc.setLocalDescription(await pc.createOffer())
            offer = {'type': pc.localDescription.type, 'sdp': pc.localDescription.sdp}
            async with ClientSession(timeout=ClientTimeout(total=15)) as session:
                async with session.post(DISPATCH + '/webrtc/publish', json=offer) as response:
                    response.raise_for_status()
                    answer = await response.json()
            await pc.setRemoteDescription(RTCSessionDescription(**answer))
        except BaseException:
            await self.stop()
            raise

    def status(self):
        return {
            'actor_id': self.actor_id,
            'state': self.pc.connectionState if self.pc else 'idle',
            'camera_frames': self.camera.count if self.camera else 0,
            'sent_frames': self.track.index if self.track else 0,
        }


MANAGER = web.AppKey('manager', Manager)


async def start(request):
    manager = request.app[MANAGER]
    try:
        data = await request.json()
        if not isinstance(data, dict):
            raise ValueError('Expected a JSON object')
        synthetic = data.get('synthetic', False)
        actor_id = data.get('actor_id')
        valid_actor = type(actor_id) is int and 0 < actor_id <= 0xFFFFFFFF
        if not isinstance(synthetic, bool) or not (valid_actor or (synthetic and actor_id is None)):
            raise ValueError('Provide positive integer actor_id or synthetic=true')
        async with manager.lock:
            await manager.start(actor_id, synthetic)
            return web.json_response(manager.status())
    except Exception as exc:
        log.exception('Start failed')
        return web.json_response({'error': str(exc)}, status=400 if isinstance(exc, ValueError) else 502)


async def stop(request):
    manager = request.app[MANAGER]
    async with manager.lock:
        await manager.stop()
        return web.json_response(manager.status())


async def status(request):
    return web.json_response(request.app[MANAGER].status())


async def cleanup(app):
    manager = app[MANAGER]
    async with manager.lock:
        await manager.stop()


def build_app():
    app = web.Application()
    app[MANAGER] = Manager()
    app.add_routes([web.post('/video/start', start), web.post('/video/stop', stop), web.get('/video/status', status)])
    app.on_cleanup.append(cleanup)
    return app


if __name__ == '__main__':
    web.run_app(build_app(), host=os.getenv('VIDEO_MANAGER_HOST', '127.0.0.1'),
                port=int(os.getenv('VIDEO_MANAGER_PORT', '8081')))
