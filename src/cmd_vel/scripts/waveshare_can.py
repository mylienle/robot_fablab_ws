#!/usr/bin/env python3
"""Waveshare USB-CAN adapter serial protocol."""

import threading
import time

import serial


class WaveshareCAN:
    def __init__(self, port='/dev/usbcan', baudrate=2000000, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._fd = None
        self._rx_running = False
        self._rx_thread = None

    def open(self):
        self._fd = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=self.timeout,
            write_timeout=self.timeout,
        )
        self._fd.reset_input_buffer()
        print(f'Serial port opened: {self.port} @ {self.baudrate} baud')

    def close(self):
        self._rx_running = False
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=2.0)
        if self._fd and self._fd.is_open:
            self._fd.close()
            self._fd = None
            print('Serial port closed')

    def send(self, can_id, data):
        if not self._fd or not self._fd.is_open:
            raise RuntimeError('Serial port is not open')

        padded = list(data[:8])
        if len(padded) < 8:
            padded.extend([0] * (8 - len(padded)))

        frame = bytearray([0xAA, 0xC8, can_id & 0xFF, (can_id >> 8) & 0xFF])
        frame.extend(padded)
        frame.append(0x55)
        self._fd.write(frame)

    def _read_exact(self, length):
        buf = bytearray()
        start = time.monotonic()
        while len(buf) < length:
            chunk = self._fd.read(length - len(buf))
            if chunk:
                buf.extend(chunk)
            elif time.monotonic() - start >= self.timeout:
                return None
            else:
                time.sleep(0.001)
        return bytes(buf)

    def receive(self):
        if not self._fd or not self._fd.is_open:
            raise RuntimeError('Serial port is not open')

        while True:
            b = self._read_exact(1)
            if b and b[0] == 0xAA:
                break

        if not self._read_exact(3):
            raise RuntimeError('Failed to read header')
        if not self._read_exact(1):
            raise RuntimeError('Failed to read CMD byte')
        idl = self._read_exact(1)
        if not idl:
            raise RuntimeError('Failed to read IDL')
        idh = self._read_exact(3)
        if not idh:
            raise RuntimeError('Failed to read IDH')
        if not self._read_exact(1):
            raise RuntimeError('Failed to read length')
        data = self._read_exact(8)
        if not data:
            raise RuntimeError('Failed to read data bytes')
        if not self._read_exact(1):
            raise RuntimeError('Failed to read tail byte')

        can_id = idl[0] | (idh[0] << 8)
        return can_id, list(data)

    def start_receive_loop(self, callback):
        if self._rx_thread and self._rx_thread.is_alive():
            print('Receive loop already running.')
            return

        self._rx_running = True
        self._rx_thread = threading.Thread(
            target=self._receive_worker, args=(callback,), daemon=True)
        self._rx_thread.start()
        print('Receive loop started (thread)')

    def _receive_worker(self, callback):
        while self._rx_running:
            try:
                can_id, data = self.receive()
                callback(can_id, data)
            except Exception as exc:
                print(f'Error in receive loop: {exc}. Retrying...')
                if self._fd and self._fd.is_open:
                    self._fd.reset_input_buffer()
                time.sleep(0.1)
