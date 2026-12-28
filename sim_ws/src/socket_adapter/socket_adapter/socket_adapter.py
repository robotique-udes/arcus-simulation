#!/usr/bin/env python3
"""Bridge a foxglove_bridge WebSocket and the local ROS 2 graph (see arcus-documentation)."""

import asyncio
import concurrent.futures
import itertools
import json
import re
import struct
import threading

import rclpy
import websockets
from std_msgs.msg import String
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node, NodeNameNonExistentError
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message, get_service


# foxglove_bridge refuses clients that do not announce this sub-protocol.
SUBPROTOCOL = "foxglove.sdk.v1"

OP_MESSAGE_DATA = 0x01
OP_CLIENT_MESSAGE = 0x01

# Message data: opcode (B), subscription id (I), timestamp ns (Q), then the CDR payload.
HEADER = struct.Struct("<BIQ")

OP_SERVICE_CALL_REQUEST = 0x02
OP_SERVICE_CALL_RESPONSE = 0x03

# Service request/response: opcode (B), service id (I), call id (I),
# encoding length (I), encoding, CDR payload.
SERVICE_HEADER = struct.Struct("<BIII")
CDR = b"cdr"

# Remote nodes that need a local stand-in are found through their get_parameters service.
GET_PARAMETERS_SUFFIX = "/get_parameters"


class Adapter:

    def __init__(self, node: Node, loop: asyncio.AbstractEventLoop):
        self.node = node
        self.loop = loop
        self.log = node.get_logger()
        self.status_pub = node.create_publisher(
            String,
            "/socket_adapter/status",
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        node.declare_parameter(
            "url",
            "ws://localhost:8765",
        )

        node.declare_parameter(
            "from_remote",
            [".*"],
        )

        node.declare_parameter(
            "to_remote",
            Parameter.Type.STRING_ARRAY,
        )

        node.declare_parameter(
            "local_prefix",
            "",
        )

        node.declare_parameter(
            "latched_topics",
            ["/tf_static", "/map", ".*_description"],
        )

        node.declare_parameter(
            "services_from_remote",
            [".*"],
        )

        node.declare_parameter(
            "param_nodes",
            True,
        )

        node.declare_parameter(
            "service_timeout",
            5.0,
        )

        self.url = node.get_parameter("url").value
        self.from_remote = node.get_parameter("from_remote").value
        self.to_remote_specs = node.get_parameter("to_remote").value
        self.local_prefix = node.get_parameter("local_prefix").value
        self.latched_topics = node.get_parameter("latched_topics").value
        self.services_from_remote = (
            node.get_parameter("services_from_remote").value
        )
        self.param_nodes_enabled = node.get_parameter("param_nodes").value
        self.service_timeout = node.get_parameter("service_timeout").value

        if not self.url:
            raise RuntimeError(
                "Parameter 'url' must be specified, e.g. "
                "url:=ws://robot-ip:8765"
            )

        self.patterns = [
            re.compile(pattern)
            for pattern in self.from_remote
        ]
        self.latched_patterns = [
            re.compile(pattern)
            for pattern in self.latched_topics
        ]
        self.service_patterns = [
            re.compile(pattern)
            for pattern in self.services_from_remote
        ]

        self.out_queue: asyncio.Queue = asyncio.Queue(maxsize=1000)

        self.to_remote = {}

        for i, spec in enumerate(self.to_remote_specs, start=1):
            topic, separator, type_str = spec.partition(":")

            if not separator or not topic or not type_str:
                raise RuntimeError(
                    "Each 'to_remote' entry must be TOPIC:TYPE, "
                    f"got '{spec}'"
                )

            self.to_remote[topic] = (type_str, i)

        # Never mirror back a topic we send to the remote: it would loop forever.
        self.blocked_remote_topics = set(self.to_remote)

        self.local_pubs = {}
        self.local_subs = []

        self.sub_to_pub = {}

        self.remote_can_publish = False

        self.ws = None

        self.local_srvs = {}
        self.remote_services = {}
        self.param_nodes = {}
        self.pending_calls = {}
        self.call_ids = itertools.count(1)

        self.service_group = ReentrantCallbackGroup()

        self._setup_local_subscriptions()
        self._publish_status(False, [])

    def _publish_status(self, connected, channels):
        msg = String()
        msg.data = json.dumps(
            {
                "connected": connected,
                "topics": [
                    {
                        "name": channel["topic"],
                        "type": channel.get("schemaName", ""),
                    }
                    for channel in channels
                ],
            }
        )
        self.status_pub.publish(msg)

    def _setup_local_subscriptions(self):
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        for topic, (type_str, chan_id) in self.to_remote.items():
            msg_cls = get_message(type_str)

            # chan_id=chan_id binds the value now (late-binding closure).
            def cb(raw, chan_id=chan_id):
                # rclpy thread: asyncio objects must be touched from the loop thread only.
                self.loop.call_soon_threadsafe(
                    self._enqueue,
                    chan_id,
                    bytes(raw),  # `raw` is already-serialized CDR data
                )

            self.local_subs.append(
                self.node.create_subscription(
                    msg_cls,
                    topic,
                    cb,
                    qos,
                    raw=True,  # give us the serialized bytes, don't deserialize
                )
            )

            self.log.info(
                f"local -> remote: {topic} ({type_str})"
            )

    def _enqueue(self, chan_id: int, payload: bytes):
        if self.out_queue.full():
            # Queue full: drop the oldest so the freshest data gets through.
            self.out_queue.get_nowait()

        self.out_queue.put_nowait((chan_id, payload))

    async def _sender(self, ws):
        while True:
            chan_id, payload = await self.out_queue.get()

            if self.remote_can_publish:
                await ws.send(
                    struct.pack(
                        "<BI",
                        OP_CLIENT_MESSAGE,
                        chan_id,
                    ) + payload
                )

    async def _advertise_client_channels(self, ws):
        channels = [
            {
                "id": chan_id,
                "topic": topic,
                "encoding": "cdr",
                "schemaName": type_str,
            }
            for topic, (type_str, chan_id) in self.to_remote.items()
        ]

        if channels:
            await ws.send(
                json.dumps(
                    {
                        "op": "advertise",
                        "channels": channels,
                    }
                )
            )

    def _wanted(self, topic: str) -> bool:
        if topic in self.blocked_remote_topics:
            return False

        return any(
            pattern.fullmatch(topic)
            for pattern in self.patterns
        )

    async def _handle_advertise(
        self,
        ws,
        channels,
        next_sub_id,
    ):
        subs = []

        for ch in channels:
            topic = ch["topic"]

            if (
                ch.get("encoding") != "cdr"
                or not self._wanted(topic)
            ):
                continue

            try:
                msg_cls = get_message(ch["schemaName"])
            except Exception as e:
                self.log.warning(
                    f"skip {topic}: cannot load "
                    f"{ch['schemaName']} ({e})"
                )
                continue

            local_topic = self.local_prefix + topic

            # Latched remote topics need a TRANSIENT_LOCAL publisher,
            # or late subscribers get nothing.
            latched = any(
                pattern.fullmatch(topic)
                for pattern in self.latched_patterns
            )

            if local_topic not in self.local_pubs:
                qos = QoSProfile(
                    depth=10,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=(
                        DurabilityPolicy.TRANSIENT_LOCAL
                        if latched
                        else DurabilityPolicy.VOLATILE
                    ),
                )

                self.local_pubs[local_topic] = (
                    self.node.create_publisher(
                        msg_cls,
                        local_topic,
                        qos,
                    )
                )

            sub_id = next_sub_id()

            self.sub_to_pub[sub_id] = (
                self.local_pubs[local_topic]
            )

            subs.append(
                {
                    "id": sub_id,
                    "channelId": ch["id"],
                }
            )

            self.log.info(
                f"remote -> local: "
                f"{topic} -> {local_topic}"
                + (" (latched)" if latched else "")
            )

        if subs:
            await ws.send(
                json.dumps(
                    {
                        "op": "subscribe",
                        "subscriptions": subs,
                    }
                )
            )

    def _handle_binary(self, data: bytes):
        if not data:
            return

        if data[0] == OP_SERVICE_CALL_RESPONSE:
            self._handle_service_response(data)
            return

        if (
            len(data) < HEADER.size
            or data[0] != OP_MESSAGE_DATA
        ):
            return

        _, sub_id, _timestamp = HEADER.unpack_from(data)

        pub = self.sub_to_pub.get(sub_id)

        if pub is not None:
            pub.publish(data[HEADER.size:])

    def _service_wanted(self, name: str) -> bool:
        return any(
            pattern.fullmatch(name)
            for pattern in self.service_patterns
        )

    def _foreign_service_servers(self) -> set:
        """Return services served by other local nodes, not mere clients.

        Mirroring one would put two servers on one name.
        """
        own_node = (self.node.get_name(), self.node.get_namespace())
        servers = set()

        for name, namespace in self.node.get_node_names_and_namespaces():
            if (name, namespace) == own_node:
                continue
            try:
                servers.update(
                    service
                    for service, _types
                    in self.node.get_service_names_and_types_by_node(
                        name,
                        namespace,
                    )
                )
            except NodeNameNonExistentError:
                continue

        return servers

    def _handle_advertise_services(self, services):
        foreign_services = self._foreign_service_servers()

        for s in services:
            name = s["name"]
            type_str = s["type"]
            local_name = self.local_prefix + name

            # Older bridges omit the encoding: it is CDR then.
            encoding = s.get("request", {}).get("encoding", "cdr")
            if encoding != "cdr" or not self._service_wanted(name):
                continue

            if local_name in self.local_srvs:
                srv, old_id = self.local_srvs[local_name]
                self.remote_services.pop(old_id, None)
                self.local_srvs[local_name] = (srv, s["id"])
                self.remote_services[s["id"]] = local_name
                continue

            if local_name in foreign_services:
                self.log.warning(
                    f"skip service {name}: {local_name} already exists "
                    f"locally (set local_prefix to mirror it)"
                )
                continue

            try:
                srv_cls = get_service(type_str)
            except Exception as e:
                self.log.warning(
                    f"skip service {name}: cannot load {type_str} ({e})"
                )
                continue

            # Bind local_name and srv_cls now (late-binding closure).
            def cb(request, response, local_name=local_name, srv_cls=srv_cls):
                # rclpy thread: run the call in the asyncio loop and block until it is done.
                future = asyncio.run_coroutine_threadsafe(
                    self._call_remote(
                        local_name,
                        serialize_message(request),
                    ),
                    self.loop,
                )
                try:
                    payload = future.result(timeout=self.service_timeout)
                    return deserialize_message(payload, srv_cls.Response)
                except concurrent.futures.TimeoutError:
                    future.cancel()
                    self.log.warning(
                        f"service {local_name}: no answer from the robot "
                        f"after {self.service_timeout}s"
                    )
                except Exception as e:
                    self.log.warning(f"service {local_name} failed: {e}")
                # ROS 2 services cannot return an error: answer with an empty response.
                return response

            srv = self.node.create_service(
                srv_cls,
                local_name,
                cb,
                callback_group=self.service_group,
            )
            self.local_srvs[local_name] = (srv, s["id"])
            self.remote_services[s["id"]] = local_name

            self.log.info(f"service remote -> local: {name} -> {local_name}")

            if (
                self.param_nodes_enabled
                and local_name.endswith(GET_PARAMETERS_SUFFIX)
            ):
                self._add_param_node(local_name)

    def _add_param_node(self, get_parameters_name: str):
        """Empty local node named like the remote one: `ros2 param` needs the node in the graph."""
        full_name = get_parameters_name[:-len(GET_PARAMETERS_SUFFIX)]
        namespace, _, name = full_name.rpartition("/")
        namespace = namespace or "/"

        local_nodes = {
            namespace_.rstrip("/") + "/" + name_
            for name_, namespace_ in self.node.get_node_names_and_namespaces()
        }
        if full_name in local_nodes:
            return

        try:
            self.param_nodes[get_parameters_name] = rclpy.create_node(
                name,
                namespace=namespace,
                context=self.node.context,
                # No parameter services of its own: they would clash with the forwarded ones.
                start_parameter_services=False,
                enable_rosout=False,
                # The launch global `-r __node:=socket_adapter` would rename the stand-in too.
                use_global_arguments=False,
            )
        except Exception as e:
            self.log.warning(f"cannot create stand-in node {full_name}: {e}")
            return

        self.log.info(f"parameters remote -> local: node {full_name}")

    def _remove_service(self, local_name: str):
        srv, remote_id = self.local_srvs.pop(local_name)
        self.remote_services.pop(remote_id, None)
        self.node.destroy_service(srv)

        param_node = self.param_nodes.pop(local_name, None)
        if param_node is not None:
            param_node.destroy_node()

    def _handle_unadvertise_services(self, service_ids):
        for service_id in service_ids:
            local_name = self.remote_services.get(service_id)
            if local_name is not None:
                self._remove_service(local_name)
                self.log.info(f"service removed: {local_name}")

    async def _call_remote(self, local_name: str, request: bytes) -> bytes:
        entry = self.local_srvs.get(local_name)
        if entry is None or self.ws is None:
            raise ConnectionError("not connected to the bridge")
        _srv, service_id = entry

        call_id = next(self.call_ids)
        future = self.loop.create_future()
        self.pending_calls[call_id] = future

        try:
            await self.ws.send(
                SERVICE_HEADER.pack(
                    OP_SERVICE_CALL_REQUEST,
                    service_id,
                    call_id,
                    len(CDR),
                ) + CDR + request
            )
            return await future
        finally:
            self.pending_calls.pop(call_id, None)

    def _handle_service_response(self, data: bytes):
        if len(data) < SERVICE_HEADER.size:
            return

        _, _service_id, call_id, encoding_len = (
            SERVICE_HEADER.unpack_from(data)
        )
        future = self.pending_calls.get(call_id)

        if future is not None and not future.done():
            future.set_result(data[SERVICE_HEADER.size + encoding_len:])

    def _handle_service_failure(self, msg):
        future = self.pending_calls.get(msg.get("callId"))

        if future is not None and not future.done():
            future.set_exception(
                RuntimeError(msg.get("message", "service call failed"))
            )

    def _clear_services(self):
        """Fail pending calls and drop proxies: ids change, the bridge re-advertises."""
        for future in self.pending_calls.values():
            if not future.done():
                future.set_exception(
                    ConnectionError("connection to the bridge lost")
                )
        self.pending_calls.clear()

        for local_name in list(self.local_srvs):
            self._remove_service(local_name)

    async def run(self):
        delay = 1.0

        while True:
            try:
                async with websockets.connect(
                    self.url,
                    subprotocols=[SUBPROTOCOL],  # required by foxglove_bridge
                    max_size=None,               # no limit on message size
                ) as ws:

                    self.log.info(
                        f"connected to {self.url}"
                    )

                    delay = 1.0

                    await self._session(ws)

            except (
                OSError,
                websockets.WebSocketException,
            ) as e:

                self.log.warning(
                    f"connection lost at {self.url}: {e}; "
                    f"retrying in {delay:.0f}s"
                )

            await asyncio.sleep(delay)

            delay = min(delay * 2, 10.0)

    async def _session(self, ws):
        self.sub_to_pub.clear()
        self.remote_can_publish = False
        self.ws = ws
        self._publish_status(True, [])

        counter = iter(range(1, 1 << 31))

        def next_sub_id():
            return next(counter)

        sender = asyncio.create_task(
            self._sender(ws)
        )

        try:
            async for message in ws:
                if isinstance(message, bytes):
                    self._handle_binary(message)
                    continue

                msg = json.loads(message)
                op = msg.get("op")

                if op == "serverInfo":
                    self.remote_can_publish = (
                        "clientPublish"
                        in msg.get("capabilities", [])
                    )

                    if (
                        self.to_remote
                        and not self.remote_can_publish
                    ):
                        self.log.warning(
                            "bridge lacks clientPublish capability"
                        )
                    else:
                        await self._advertise_client_channels(
                            ws
                        )

                elif op == "advertise":
                    self._publish_status(True, msg["channels"])
                    await self._handle_advertise(
                        ws,
                        msg["channels"],
                        next_sub_id,
                    )

                elif op == "advertiseServices":
                    self._handle_advertise_services(msg["services"])

                elif op == "unadvertiseServices":
                    self._handle_unadvertise_services(msg["serviceIds"])

                elif op == "serviceCallFailure":
                    self._handle_service_failure(msg)

                elif op == "status":
                    self.log.info(
                        f"bridge status: "
                        f"{msg.get('message')}"
                    )

        finally:
            sender.cancel()
            self.ws = None
            self._clear_services()
            self._publish_status(False, [])


def main(args=None):
    # Without rclpy SIGINT handler, Ctrl+C raises KeyboardInterrupt and the shutdown below runs.
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )

    node = rclpy.create_node(
        "socket_adapter"
    )

    loop = asyncio.new_event_loop()

    try:
        adapter = Adapter(node, loop)
    except Exception:
        node.destroy_node()
        rclpy.shutdown()
        raise

    # Multi-threaded: proxy service callbacks block until the robot answers.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(
        target=executor.spin,
        daemon=True,
    )

    spin_thread.start()

    try:
        loop.run_until_complete(
            adapter.run()
        )

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        loop.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
