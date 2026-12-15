#!/usr/bin/env python3
import json
import math
import struct
import sys

import rclpy
import serial
from rclpy.node import Node
from robot_interfaces.srv import VoiceCommand
from vosk import KaldiRecognizer, Model

# Audio / serial settings
BAUD = 921600
SAMPLE_RATE = 16000
SAMPLE_WIDTH = 2     # 16-bit signed PCM
CHUNK_SAMPLES = 320  # 20 ms at 16000 Hz
CHUNK_BYTES = CHUNK_SAMPLES * SAMPLE_WIDTH

ENERGY_THRESHOLD = 1500
SILENCE_CHUNKS_TO_END = 25  # ~0.5s of quiet at 20 ms/chunk
PRE_ROLL_CHUNKS = 8         # ~0.16s before speech starts
MIN_SPEECH_CHUNKS = 6       # Ignore brief clicks/taps shorter than ~120 ms


PHRASES = ["object", "pick the object", "place the object", "go to destination"]


def rms_energy(pcm_bytes: bytes) -> float:
    n = len(pcm_bytes) // SAMPLE_WIDTH
    if n == 0:
        return 0.0
    samples = struct.unpack(f"<{n}h", pcm_bytes[: n * SAMPLE_WIDTH])
    return math.sqrt(sum(s * s for s in samples) / n)


def match_command(heard: str):
    if not heard or "[unk]" in heard:
        return None
    if heard in PHRASES:
        return heard
    # Fallback: longest known phrase contained in what was heard
    for phrase in sorted(PHRASES, key=len, reverse=True):
        if phrase in heard:
            return phrase
    return None


class VoiceRecognizerNode(Node):
    def __init__(self):
        super().__init__("voice_recognizer_node")
        self.port = self.declare_parameter("port", "COM5").value
        model_path = self.declare_parameter(
            "model_path", "vosk-model-small-en-us-0.15").value
        self.pub = self.create_client(VoiceCommand, "voice_command")

        grammar = json.dumps(PHRASES + ["[unk]"])
        self.rec = KaldiRecognizer(Model(model_path), SAMPLE_RATE, grammar)

    def send_command(self, command):

        if not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning("Voice command service unavailable")
            return

        request = VoiceCommand.Request()

        request.command = command
        self.get_logger().info(f"Sending request: {command}")
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None:
            response = future.result()
            if response.accepted:
                self.get_logger().info(f"Command accepted: {response.message}")
            else:
                self.get_logger().warning(f"Command rejected: {response.message}")
        else:
            self.get_logger().error(f"Service call failed: {future.exception()}")


    def recognise(self, audio: bytes):
        self.rec.Reset()
        self.rec.AcceptWaveform(audio)
        heard = json.loads(self.rec.FinalResult()).get("text", "").strip().lower()
        command = match_command(heard)

        if command:
            self.get_logger().info(f"Detected command: '{command}'")
            self.send_command(command)

        elif heard:
            self.get_logger().info(f"Ignored: '{heard}'")

    def listen(self):
        speaking = False
        silence_chunks = 0
        speech_chunks = 0
        pre_roll = []
        utterance = bytearray()

        with serial.Serial(self.port, BAUD, timeout=1) as ser:
            ser.reset_input_buffer()
            self.get_logger().info(
                f"Listening on {self.port} (threshold={ENERGY_THRESHOLD}) "
                f"for: {', '.join(PHRASES)}")

            while rclpy.ok():
                data = ser.read(CHUNK_BYTES)
                if len(data) < CHUNK_BYTES:
                    continue

                energy = rms_energy(data)

                if not speaking:
                    pre_roll.append(data)
                    if len(pre_roll) > PRE_ROLL_CHUNKS:
                        pre_roll.pop(0)

                    if energy > ENERGY_THRESHOLD:
                        speaking = True
                        silence_chunks = 0
                        speech_chunks = 1
                        # pre_roll already ends with the current chunk
                        utterance = bytearray(b"".join(pre_roll))
                else:
                    utterance.extend(data)
                    if energy > ENERGY_THRESHOLD:
                        speech_chunks += 1
                        silence_chunks = 0
                    else:
                        silence_chunks += 1

                    if silence_chunks >= SILENCE_CHUNKS_TO_END:
                        if speech_chunks >= MIN_SPEECH_CHUNKS:
                            self.recognise(bytes(utterance))
                        speaking = False
                        pre_roll.clear()


def main():
    rclpy.init()
    node = VoiceRecognizerNode()
    try:
        node.listen()
    except serial.SerialException as e:
        node.get_logger().error(f"Serial error: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()