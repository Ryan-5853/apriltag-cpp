"""Bounded nonblocking writes for the Linux calibration UART."""

import os
import select
import time

import serial


class PosixSerial(serial.Serial):
    def write(self, data):
        timeout = self.write_timeout
        if not timeout:
            return super().write(data)
        fd = self.fileno()
        remaining = memoryview(data).cast('B')
        size = len(remaining)
        deadline = time.monotonic() + timeout
        while remaining:
            try:
                accepted = os.write(fd, remaining)
            except BlockingIOError:
                accepted = 0
            except OSError as exc:
                raise serial.SerialException(f'串口写入失败（{self.port}）：{exc}') from exc
            remaining = remaining[accepted:]
            if not remaining:
                # A complete write has already been accepted by the driver.
                # Do not wait for permission to write another packet.
                break

            budget = deadline - time.monotonic()
            try:
                if budget > 0 and select.select([], [fd], [], budget)[1] and time.monotonic() < deadline:
                    continue
            except OSError as exc:
                raise serial.SerialException(f'等待串口可写失败（{self.port}）：{exc}') from exc
            try:
                queued = str(self.out_waiting)
            except OSError:
                queued = '未知'
            raise serial.SerialTimeoutException(
                f'串口写入超时（{self.port}，已提交 {size - len(remaining)}/{size} 字节，发送队列 {queued} 字节）')
        return size
