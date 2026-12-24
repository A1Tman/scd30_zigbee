"""ZHA quirk for the SCD30 Zigbee sensor (https://github.com/A1Tman/scd30_zigbee)."""

from zigpy.profiles import zha
from zigpy.quirks import CustomCluster, CustomDevice
from zigpy.zcl.clusters.general import Basic, Identify, Ota
from zigpy.zcl.clusters.homeautomation import Diagnostic
from zigpy.zcl.clusters.measurement import (
    CarbonDioxideConcentration,
    RelativeHumidity,
    TemperatureMeasurement,
)
import zigpy.types as t
from zhaquirks.const import (
    DEVICE_TYPE,
    ENDPOINTS,
    INPUT_CLUSTERS,
    MODELS_INFO,
    OUTPUT_CLUSTERS,
    PROFILE_ID,
)


class CO2ControlCluster(CustomCluster, Diagnostic):
    """SCD30 control cluster exposed by the ESP32 firmware."""

    cluster_id = 0xFC00
    name = "CO2 Control"
    ep_attribute = "co2_control"

    attributes = {
        0x0000: ("auto_calibrate", t.Bool),
        0x0001: ("temp_offset_x100", t.int16s),
        0x0002: ("pressure_comp_mbar", t.uint16_t),
        0x0003: ("altitude_comp_m", t.uint16_t),
        0x0004: ("force_recalibration_ppm", t.uint16_t),
    }

    server_commands = {}
    client_commands = {}


def _signature(output_clusters):
    return {
        MODELS_INFO: [("ESPRESSIF", "esp32c6")],
        ENDPOINTS: {
            12: {
                PROFILE_ID: zha.PROFILE_ID,
                DEVICE_TYPE: 0xFFF2,
                INPUT_CLUSTERS: [
                    Basic.cluster_id,
                    Identify.cluster_id,
                    CarbonDioxideConcentration.cluster_id,
                    TemperatureMeasurement.cluster_id,
                    RelativeHumidity.cluster_id,
                    CO2ControlCluster.cluster_id,
                ],
                OUTPUT_CLUSTERS: output_clusters,
            },
        },
    }


def _replacement(output_clusters):
    return {
        ENDPOINTS: {
            12: {
                PROFILE_ID: zha.PROFILE_ID,
                DEVICE_TYPE: 0xFFF2,
                INPUT_CLUSTERS: [
                    Basic,
                    Identify,
                    CarbonDioxideConcentration,
                    TemperatureMeasurement,
                    RelativeHumidity,
                    CO2ControlCluster,
                ],
                OUTPUT_CLUSTERS: output_clusters,
            },
        },
    }


class ESP32CO2Device(CustomDevice):
    """Firmware 1.1.0 and later, with updates over Zigbee."""

    signature = _signature([Ota.cluster_id])
    replacement = _replacement([Ota])


class ESP32CO2DeviceNoOta(CustomDevice):
    """Firmware up to 1.0.20."""

    signature = _signature([])
    replacement = _replacement([])
