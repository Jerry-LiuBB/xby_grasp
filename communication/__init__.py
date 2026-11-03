from .mqtt_service import TargetRecognitionMqttService
from .protocol import MqttEnvelope, TopicFactory


def __getattr__(name):
    # HardwareRecognitionRuntime pulls optional heavy dependencies; import lazily.
    if name == "HardwareRecognitionRuntime":
        from .hardware_runtime import HardwareRecognitionRuntime

        return HardwareRecognitionRuntime
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["MqttEnvelope", "TopicFactory", "TargetRecognitionMqttService", "HardwareRecognitionRuntime"]
