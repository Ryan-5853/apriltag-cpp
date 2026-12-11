import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import serial

from serial_transport import PosixSerial
from sts import BROADCAST, STSBus, SYNC_WRITE, packet


class SerialTransportTest(unittest.TestCase):
    def setUp(self):
        self.port = SimpleNamespace(fileno=lambda: 17, write_timeout=.1,
                                    port='/dev/ttyS6', out_waiting=6)

    def test_full_write_does_not_wait_for_the_next_pollout(self):
        with patch('serial_transport.os.write', return_value=4), patch(
                'serial_transport.select.select', return_value=([], [], [])) as wait:
            self.assertEqual(PosixSerial.write(self.port, b'abcd'), 4)
            wait.assert_not_called()

    def test_partial_write_waits_and_sends_only_the_remaining_bytes(self):
        payloads = []

        def write(_fd, data):
            payloads.append(bytes(data))
            return 2

        with patch('serial_transport.os.write', side_effect=write), patch(
                'serial_transport.select.select', return_value=([], [17], [])) as wait:
            self.assertEqual(PosixSerial.write(self.port, b'abcd'), 4)
            wait.assert_called_once()
        self.assertEqual(payloads, [b'abcd', b'cd'])

    def test_true_timeout_reports_bytes_already_accepted_and_pending(self):
        with patch('serial_transport.os.write', return_value=2) as write, patch(
                'serial_transport.select.select', return_value=([], [], [])):
            with self.assertRaisesRegex(serial.SerialTimeoutException, '已提交 2/4 字节，发送队列 6 字节'):
                PosixSerial.write(self.port, b'abcd')
            write.assert_called_once()

    def test_sts_bus_adds_the_failed_instruction_to_the_timeout(self):
        mock_port = Mock()
        mock_port.write.side_effect = serial.SerialTimeoutException('测试超时')
        with self.assertRaisesRegex(serial.SerialTimeoutException, '广播 指令 0x83'):
            STSBus(mock_port).transmit(packet(BROADCAST, SYNC_WRITE), expect_response=False)


if __name__ == '__main__':
    unittest.main()
