from typing import Literal, TypedDict

from pydantic import BaseModel

# The following types deviate from the python naming convention as
# they are required to match the types used in the webui

VideoTransformType = Literal[
    "none",
    "clockwise",
    "counterclockwise",
    "rotate-180",
    "horizontal-flip",
    "vertical-flip",
    "upper-left-diagonal",
    "upper-right-diagonal",
    "automatic",
]

CameraAction = Literal[
    "group-description",
    "kill-stream",
    "request-groups",
    "request-stream",
    "group-terminated",
    "device-disconnect",
    "device-connect",
]


class Resolution(TypedDict):
    width: int
    height: int


class Device(BaseModel):
    name: str | None = None
    dev: str
    hostname: str
    isVirtual: bool | None = None


class CameraEventData(BaseModel):
    resolution: Resolution | None = None
    transform: VideoTransformType | None = None
    forceRestart: bool | None = None
    redirect: Device | None = None


class CameraEventType(BaseModel):
    type: Literal["camera"]
    action: CameraAction
    target: Device | None = None
    devices: list[Device] | None = None
    data: CameraEventData | None = None
