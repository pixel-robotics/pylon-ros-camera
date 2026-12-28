#!/usr/bin/env python3
"""A GigE camera for tests: enough GigE Vision for pylon to open it as a Basler a2A3840-13gmBAS and grab.

    fake_gige_camera.py <ip of a network interface> <device user id>

It answers discovery, serves the registers of a small GenICam XML and streams images, free running or
on software trigger. pylon ignores the loopback interface, and the GigE Vision port 3956 must be free.

Control, one text line per UDP packet to 127.0.0.1:39560, answered with "ok" or the value:
    drop           silent, like a camera without a link
    up             answers again
    reboot         back to the power-on values
    get <feature>  the value of a feature, e.g. "get ExposureTime"
"""
import socket
import struct
import sys
import threading
import time

GVCP_PORT = 3956
CONTROL_PORT = 39560
WIDTH, HEIGHT = 640, 480
MONO8 = 0x01080001
XML_ADDRESS = 0x100000

# bootstrap registers of the GigE Vision standard
MANUFACTURER, MODEL, VERSION, SERIAL, USER_ID = 0x48, 0x68, 0x88, 0xD8, 0xE8
XML_URL, HEARTBEAT_TIMEOUT, CONTROL_PRIVILEGE = 0x200, 0x938, 0xA00
STREAM_PORT, PACKET_SIZE, PACKET_DELAY, STREAM_ADDRESS = 0xD00, 0xD04, 0xD08, 0xD18

# name: (kind, power-on value, range or enum entries, address if it is not one of the camera's own registers)
FEATURES = {
    "Width": ("int", WIDTH, (WIDTH, WIDTH)),
    "Height": ("int", HEIGHT, (HEIGHT, HEIGHT)),
    "OffsetX": ("int", 0, (0, 0)),
    "OffsetY": ("int", 0, (0, 0)),
    "PayloadSize": ("int", WIDTH * HEIGHT, (0, 2**31 - 1)),
    "PixelFormat": ("enum", MONO8, {"Mono8": MONO8}),
    "PixelSize": ("enum", 8, {"Bpp8": 8}),
    "AcquisitionMode": ("enum", 2, {"SingleFrame": 0, "Continuous": 2}),
    "AcquisitionStart": ("command", 0, None),
    "AcquisitionStop": ("command", 0, None),
    "AcquisitionFrameRateEnable": ("bool", 0, None),
    "AcquisitionFrameRate": ("float", 100.0, (0.08, 1000.0)),
    "ResultingFrameRate": ("float", 13.0, (0.0, 1000.0)),
    "TriggerSelector": ("enum", 1, {"FrameStart": 1}),
    "TriggerMode": ("enum", 0, {"Off": 0, "On": 1}),
    "TriggerSource": ("enum", 0, {"Software": 0, "Line1": 1}),
    "TriggerSoftware": ("command", 0, None),
    "ExposureMode": ("enum", 0, {"Timed": 0}),
    "ExposureTime": ("float", 777.0, (19.0, 999999.0)),
    "Gain": ("float", 1.0, (0.0, 48.0)),
    "Gamma": ("float", 1.0, (0.0, 4.0)),
    "ChunkModeActive": ("bool", 0, None),
    "UserOutputSelector": ("enum", 1, {"UserOutput1": 1}),
    "UserOutputValue": ("bool", 0, None),
    "GevSCFTD": ("int", 0, (0, 10**8)),
    "GevSCPSPacketSize": ("int", 1500, (220, 9000), PACKET_SIZE),
    "GevSCPD": ("int", 0, (0, 10**5), PACKET_DELAY),
}
ADDRESS = {
    name: feature[3] if len(feature) > 3 else 0x20000 + 4 * i for i, (name, feature) in enumerate(FEATURES.items())
}


def register(tag, name, address, length, access="RW", extra=""):
    return (
        f'<{tag} Name="{name}"><Address>{address}</Address><Length>{length}</Length>'
        f"<AccessMode>{access}</AccessMode><pPort>Device</pPort><Cachable>NoCache</Cachable>{extra}</{tag}>"
    )


def feature_xml(name):
    kind, _, values = FEATURES[name][:3]
    value = f"<pValue>{name}Reg</pValue>"
    big_endian = "<Endianess>BigEndian</Endianess>"
    if kind == "float":
        reg = register("FloatReg", f"{name}Reg", ADDRESS[name], 4, extra=big_endian)
        return f'<Float Name="{name}">{value}<Min>{values[0]}</Min><Max>{values[1]}</Max></Float>{reg}'
    access = "WO" if kind == "command" else "RW"
    reg = register("IntReg", f"{name}Reg", ADDRESS[name], 4, access, "<Sign>Unsigned</Sign>" + big_endian)
    if kind == "enum":
        entries = "".join(f'<EnumEntry Name="{k}"><Value>{v}</Value></EnumEntry>' for k, v in values.items())
        return f'<Enumeration Name="{name}">{entries}{value}</Enumeration>{reg}'
    if kind == "bool":
        return f'<Boolean Name="{name}">{value}<OnValue>1</OnValue><OffValue>0</OffValue></Boolean>{reg}'
    if kind == "command":
        return f'<Command Name="{name}">{value}<CommandValue>1</CommandValue></Command>{reg}'
    return f'<Integer Name="{name}">{value}<Min>{values[0]}</Min><Max>{values[1]}</Max></Integer>{reg}'


def camera_xml():
    strings = {"DeviceModelName": (MODEL, 32), "DeviceUserID": (USER_ID, 16)}
    schema = "http://www.genicam.org/GenApi/Version_1_1"
    names = [*FEATURES, *strings, "TLParamsLocked"]
    return "".join(
        [
            '<?xml version="1.0" encoding="utf-8"?><RegisterDescription ModelName="Fake" VendorName="Basler" ',
            'StandardNameSpace="GEV" SchemaMajorVersion="1" SchemaMinorVersion="1" SchemaSubMinorVersion="0" ',
            'MajorVersion="1" MinorVersion="0" SubMinorVersion="0" ToolTip="" ',
            'ProductGuid="11111111-2222-3333-4444-555555555555" VersionGuid="11111111-2222-3333-4444-555555555556" ',
            f'xmlns="{schema}" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" ',
            f'xsi:schemaLocation="{schema} http://www.genicam.org/GenApi/GenApiSchema_Version_1_1.xsd">',
            '<Category Name="Root">' + "".join(f"<pFeature>{n}</pFeature>" for n in names) + "</Category>",
            *(feature_xml(name) for name in FEATURES),
            *(register("StringReg", name, *place, "RO") for name, place in strings.items()),
            '<Integer Name="TLParamsLocked"><Value>0</Value><Min>0</Min><Max>1</Max></Integer>',
            '<Port Name="Device"/></RegisterDescription>',
        ]
    ).encode()


class FakeCamera:
    def __init__(self, ip, user_id):
        self.ip = ip
        self.user_id = user_id
        self.xml = camera_xml()
        self.silent = False
        self.triggered = threading.Event()
        self.last_command = time.monotonic()
        self.stream_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.stream_socket.bind((ip, 0))
        self.reboot()

    def reboot(self):
        self.acquiring = False
        memory = bytearray(0x21000)
        struct.pack_into(">HHI", memory, 0x00, 1, 2, 0x80000001)  # version 1.2, device mode
        struct.pack_into(">HHI", memory, 0x08, 0, 0x0030, 0x53000001)  # MAC address
        struct.pack_into(">II", memory, 0x10, 7, 5)  # IP configuration options, current one
        memory[0x24:0x28] = socket.inet_aton(self.ip)
        memory[0x34:0x38] = socket.inet_aton("255.255.255.0")
        for address, text in (
            (MANUFACTURER, "Basler"),
            (MODEL, "a2A3840-13gmBAS"),
            (VERSION, "fake"),
            (SERIAL, "40000001"),
            (USER_ID, self.user_id),
            (XML_URL, f"Local:fake.xml;{XML_ADDRESS:x};{len(self.xml):x}"),
        ):
            memory[address : address + len(text)] = text.encode()
        for address, value in ((0x600, 1), (0x904, 1), (0x934, 0x80000006), (HEARTBEAT_TIMEOUT, 3000), (0x940, 10**9)):
            struct.pack_into(">I", memory, address, value)
        for name, feature in FEATURES.items():
            struct.pack_into(">f" if feature[0] == "float" else ">I", memory, ADDRESS[name], feature[1])
        self.memory = memory

    def value(self, name):
        return struct.unpack_from(">f" if FEATURES[name][0] == "float" else ">I", self.memory, ADDRESS[name])[0]

    def register(self, address):
        return struct.unpack_from(">I", self.memory, address)[0]

    def read(self, address, length):
        if address >= XML_ADDRESS:
            address -= XML_ADDRESS
            return self.xml[address : address + length].ljust(length, b"\0")
        return bytes(self.memory[address : address + length]).ljust(length, b"\0")

    def write(self, address, data):
        if address == PACKET_SIZE:
            value = struct.unpack(">I", data)[0]
            struct.pack_into(">I", self.memory, address, value & 0xFFFF)
            if value & 0x80000000:  # test packet, pylon looks for the largest one that arrives
                self.send_stream(bytes((value & 0xFFFF) - 28))
            return
        if address + len(data) <= len(self.memory):
            self.memory[address : address + len(data)] = data
        if address == ADDRESS["AcquisitionStart"]:
            self.triggered.clear()
            self.acquiring = True
        elif address == ADDRESS["AcquisitionStop"]:
            self.acquiring = False
        elif address == ADDRESS["TriggerSoftware"]:
            self.triggered.set()

    def answer(self, packet):
        """Answer to a GVCP command, None for none."""
        if self.silent or len(packet) < 8:
            return None
        flags, command, length, request = struct.unpack_from(">xBHHH", packet)
        payload = packet[8 : 8 + length]
        if command == 0x02:  # discovery
            return struct.pack(">HHHH", 0, 0x03, 0xF8, request) + self.read(0, 0xF8)
        self.last_command = time.monotonic()
        status = 0
        if command == 0x80:  # read registers
            addresses = struct.unpack(f">{length // 4}I", payload)
            data = b"".join(self.read(address, 4) for address in addresses)
        elif command == 0x82:  # write registers
            for i in range(0, length, 8):
                self.write(struct.unpack_from(">I", payload, i)[0], payload[i + 4 : i + 8])
            data = struct.pack(">HH", 0, length // 8)
        elif command == 0x84:  # read memory
            address, count = struct.unpack(">IxxH", payload)
            data = payload[:4] + self.read(address, count)
        elif command == 0x86:  # write memory
            self.write(struct.unpack_from(">I", payload)[0], payload[4:])
            data = struct.pack(">HH", 0, length - 4)
        else:
            status, data = 0x8001, b""  # not implemented
        return struct.pack(">HHHH", status, command + 1, len(data), request) + data if flags & 1 else None

    def send_stream(self, packet):
        port = self.register(STREAM_PORT) & 0xFFFF
        if port and not self.silent:
            address = socket.inet_ntoa(bytes(self.memory[STREAM_ADDRESS : STREAM_ADDRESS + 4]))
            self.stream_socket.sendto(packet, (address, port))

    def stream(self):
        block = 0
        while True:
            silence = time.monotonic() - self.last_command
            if self.register(CONTROL_PRIVILEGE) and silence > self.register(HEARTBEAT_TIMEOUT) / 1000:
                struct.pack_into(">I", self.memory, CONTROL_PRIVILEGE, 0)  # no heartbeat: free for others
                self.acquiring = False
            if not self.acquiring:
                time.sleep(0.002)
                continue
            if self.value("TriggerMode"):
                if not self.triggered.wait(0.02):
                    continue
                self.triggered.clear()
            else:
                time.sleep(1 / (self.value("AcquisitionFrameRate") if self.value("AcquisitionFrameRateEnable") else 13))
            block = block % 0xFFFF + 1
            image = bytes([block & 0xFF]) * (WIDTH * HEIGHT)
            size = self.register(PACKET_SIZE) - 36
            parts = [image[i : i + size] for i in range(0, len(image), size)]
            leader = struct.pack(">HHQIIIIIHH", 0, 1, time.monotonic_ns(), MONO8, WIDTH, HEIGHT, 0, 0, 0, 0)
            self.send_stream(struct.pack(">HHI", 0, block, 0x01000000) + leader)
            for i, part in enumerate(parts, 1):
                self.send_stream(struct.pack(">HHI", 0, block, 0x03000000 | i) + part)
                if i % 16 == 0:
                    time.sleep(0.0002)
            trailer = struct.pack(">HHI", 0, 1, HEIGHT)
            self.send_stream(struct.pack(">HHI", 0, block, 0x02000000 | len(parts) + 1) + trailer)

    def control(self):
        control_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        control_socket.bind(("127.0.0.1", CONTROL_PORT))
        while True:
            packet, sender = control_socket.recvfrom(1000)
            command, *arguments = packet.decode().split()
            answer = "ok"
            if command in ("drop", "up"):
                self.silent = command == "drop"
            elif command == "reboot":
                self.reboot()
            elif command == "get":
                answer = str(self.value(arguments[0]))
            control_socket.sendto(answer.encode(), sender)

    def run(self):
        for loop in (self.stream, self.control):
            threading.Thread(target=loop, daemon=True).start()
        commands = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        commands.bind(("", GVCP_PORT))
        while True:
            packet, sender = commands.recvfrom(10000)
            answer = self.answer(packet)
            if answer:
                commands.sendto(answer, sender)


if __name__ == "__main__":
    FakeCamera(sys.argv[1], sys.argv[2]).run()
