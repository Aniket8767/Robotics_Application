"""Read an IODD (IO-Link Device Description) XML file into Python objects.

An IODD file describes an IO-Link device: which bits it sends and receives
every cycle (process data) and which parameters can be read or written
(index, access rights, data type, default value).

Nothing about the gripper is hardcoded here. Bit offsets, subindices,
parameter indexes, access rights and defaults are all read from the XML,
so a new IODD version only needs a new file, not new code.

This module has no ROS or MQTT dependency, so it can be unit tested alone.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

# XML namespaces used by IODD 1.1 files.
IODD_NS = "http://www.io-link.com/IODD/2010/10"
XSI_TYPE = "{http://www.w3.org/2001/XMLSchema-instance}type"
NS = {"io": IODD_NS}


class IODDError(Exception):
    """The IODD file is missing, malformed or lacks a required section."""


class AccessDeniedError(Exception):
    """A write was attempted on a read-only parameter (or a read on write-only)."""


@dataclass(frozen=True)
class BitField:
    """One named signal inside a process data byte (for example CmdClose)."""

    name: str          # short name, e.g. "CmdClose" (from textId "TI_CmdClose")
    label: str         # human text, e.g. "Command: Close Gripper"
    subindex: int
    bit_offset: int
    datatype: str      # e.g. "BooleanT"


@dataclass(frozen=True)
class ProcessDataLayout:
    """Layout of ProcessDataIn or ProcessDataOut: which bit means what."""

    pd_id: str
    bit_length: int
    fields: dict[str, BitField]

    def encode(self, values: dict[str, int | bool]) -> int:
        """Turn {"CmdClose": 1, "CmdOpen": 0} into a raw integer (e.g. 0b01)."""
        raw = 0
        for name, value in values.items():
            if name not in self.fields:
                raise KeyError(f"Unknown signal '{name}' in {self.pd_id}. "
                               f"Known: {sorted(self.fields)}")
            if value:
                raw |= 1 << self.fields[name].bit_offset
        return raw

    def decode(self, raw: int) -> dict[str, int]:
        """Turn a raw integer into {"PartGripped": 0, "GripperOpen": 1, ...}."""
        if raw < 0 or raw >= (1 << self.bit_length):
            raise ValueError(f"Raw value {raw} does not fit in {self.bit_length} bits")
        return {name: (raw >> f.bit_offset) & 1 for name, f in self.fields.items()}


@dataclass(frozen=True)
class Parameter:
    """An acyclic (on-demand) parameter such as GrippingForce or CycleCounter."""

    name: str
    var_id: str
    index: int
    access: str            # "ro", "wo" or "rw"
    datatype: str          # e.g. "UIntegerT"
    bit_length: int
    default: int
    label: str

    @property
    def readable(self) -> bool:
        return "r" in self.access

    @property
    def writable(self) -> bool:
        return "w" in self.access

    @property
    def min_value(self) -> int:
        if self.datatype == "IntegerT":
            return -(1 << (self.bit_length - 1))
        return 0

    @property
    def max_value(self) -> int:
        if self.datatype == "IntegerT":
            return (1 << (self.bit_length - 1)) - 1
        if self.datatype == "BooleanT":
            return 1
        return (1 << self.bit_length) - 1

    def validate_write(self, value: object) -> int:
        """Check access rights and range. Returns the value as int, or raises."""
        if not self.writable:
            raise AccessDeniedError(
                f"Parameter '{self.name}' (index {self.index}) is read-only "
                f"(accessRights='{self.access}')")
        if isinstance(value, bool) or not isinstance(value, (int, float, str)):
            raise ValueError(f"Value for '{self.name}' must be an integer, got {value!r}")
        try:
            number = int(str(value), 10) if isinstance(value, str) else value
        except ValueError:
            raise ValueError(f"Value for '{self.name}' must be an integer, got {value!r}") from None
        if isinstance(number, float):
            if not number.is_integer():
                raise ValueError(f"Value for '{self.name}' must be an integer, got {value!r}")
            number = int(number)
        if not self.min_value <= number <= self.max_value:
            raise ValueError(
                f"Value {number} out of range for '{self.name}' "
                f"({self.datatype}, {self.bit_length} bit: {self.min_value}..{self.max_value})")
        return number


@dataclass(frozen=True)
class IODDDevice:
    """Everything the gripper node needs to know, read from the IODD file."""

    vendor_name: str
    vendor_id: int
    device_id: int
    product_name: str
    product_id: str
    process_data_in: ProcessDataLayout
    process_data_out: ProcessDataLayout
    parameters: dict[str, Parameter]
    system_commands: tuple[int, ...] = field(default_factory=tuple)
    texts: dict[str, str] = field(default_factory=dict)

    def find_parameter(self, key: str | int) -> Parameter:
        """Look up a parameter by name ("GrippingForce") or index (64 or "64")."""
        if isinstance(key, int) or (isinstance(key, str) and key.isdigit()):
            index = int(key)
            for param in self.parameters.values():
                if param.index == index:
                    return param
            raise KeyError(f"No parameter with index {index}")
        if key in self.parameters:
            return self.parameters[key]
        raise KeyError(f"No parameter named '{key}'. Known: {sorted(self.parameters)}")

    def require_signals(self, pd_in: list[str], pd_out: list[str]) -> None:
        """Fail early if the IODD lacks signals that the application relies on."""
        missing = [n for n in pd_in if n not in self.process_data_in.fields]
        missing += [n for n in pd_out if n not in self.process_data_out.fields]
        if missing:
            raise IODDError(f"IODD file is missing required process data signals: {missing}")


# --------------------------------------------------------------------------- #
# Parsing helpers
# --------------------------------------------------------------------------- #

def _name_from_text_id(text_id: str) -> str:
    """IODD convention: textId "TI_CmdClose" -> short name "CmdClose"."""
    return text_id[3:] if text_id.startswith("TI_") else text_id


def _required(element: ET.Element | None, what: str) -> ET.Element:
    if element is None:
        raise IODDError(f"IODD file has no {what}")
    return element


def _int_attr(element: ET.Element, attr: str, what: str) -> int:
    value = element.get(attr)
    if value is None:
        raise IODDError(f"{what} is missing attribute '{attr}'")
    try:
        return int(value)
    except ValueError:
        raise IODDError(f"{what} attribute '{attr}' is not an integer: {value!r}") from None


def _read_texts(root: ET.Element) -> dict[str, str]:
    texts = {}
    for text in root.iterfind(".//io:ExternalTextCollection/io:PrimaryLanguage/io:Text", NS):
        texts[text.get("id", "")] = text.get("value", "")
    return texts


def _read_process_data(element: ET.Element, texts: dict[str, str]) -> ProcessDataLayout:
    pd_id = element.get("id", element.tag)
    bit_length = _int_attr(element, "bitLength", pd_id)
    datatype = _required(element.find("io:Datatype", NS), f"Datatype in {pd_id}")
    fields: dict[str, BitField] = {}
    for item in datatype.iterfind("io:RecordItem", NS):
        name_el = _required(item.find("io:Name", NS), f"Name in a RecordItem of {pd_id}")
        text_id = name_el.get("textId", "")
        simple = item.find("io:SimpleDatatype", NS)
        bit = BitField(
            name=_name_from_text_id(text_id),
            label=texts.get(text_id, text_id),
            subindex=_int_attr(item, "subindex", f"RecordItem in {pd_id}"),
            bit_offset=_int_attr(item, "bitOffset", f"RecordItem in {pd_id}"),
            datatype=simple.get(XSI_TYPE, "") if simple is not None else "",
        )
        if bit.bit_offset >= bit_length:
            raise IODDError(f"{bit.name} bitOffset {bit.bit_offset} exceeds {pd_id} length {bit_length}")
        fields[bit.name] = bit
    if not fields:
        raise IODDError(f"{pd_id} has no RecordItem entries")
    return ProcessDataLayout(pd_id=pd_id, bit_length=bit_length, fields=fields)


def _read_parameters(function: ET.Element, texts: dict[str, str]) -> dict[str, Parameter]:
    params: dict[str, Parameter] = {}
    for var in function.iterfind("io:VariableCollection/io:Variable", NS):
        var_id = var.get("id", "")
        datatype = _required(var.find("io:Datatype", NS), f"Datatype of {var_id}")
        name_el = var.find("io:Name", NS)
        text_id = name_el.get("textId", var_id) if name_el is not None else var_id
        name = _name_from_text_id(text_id)
        dtype = datatype.get(XSI_TYPE, "")
        bit_length = int(datatype.get("bitLength", "1" if dtype == "BooleanT" else "0"))
        if bit_length <= 0:
            raise IODDError(f"Variable {var_id} has no usable bitLength")
        default_text = var.get("defaultValue")
        params[name] = Parameter(
            name=name,
            var_id=var_id,
            index=_int_attr(var, "index", f"Variable {var_id}"),
            access=var.get("accessRights", "ro"),
            datatype=dtype,
            bit_length=bit_length,
            default=int(default_text) if default_text not in (None, "") else 0,
            label=texts.get(text_id, name),
        )
    return params


def load_iodd(path: str | Path) -> IODDDevice:
    """Parse an IODD XML file. Raises IODDError with a clear message on problems."""
    path = Path(path)
    if not path.is_file():
        raise IODDError(f"IODD file not found: {path}")
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise IODDError(f"IODD file is not valid XML: {exc}") from exc
    if root.tag != f"{{{IODD_NS}}}IODevice":
        raise IODDError(f"Not an IODD 1.1 file (root element is {root.tag})")

    texts = _read_texts(root)
    body = _required(root.find("io:ProfileBody", NS), "ProfileBody")
    identity = _required(body.find("io:DeviceIdentity", NS), "DeviceIdentity")
    function = _required(body.find("io:DeviceFunction", NS), "DeviceFunction")
    pd = _required(function.find("io:ProcessDataCollection/io:ProcessData", NS), "ProcessData")

    variant = identity.find("io:DeviceVariantCollection/io:DeviceVariant", NS)
    device_name = identity.find("io:DeviceName", NS)

    # Allowed SystemCommand values, e.g. 130 = "restore factory settings".
    system_commands = tuple(
        int(v.get("value"))
        for ref in function.iterfind("io:VariableCollection/io:StdVariableRef", NS)
        if ref.get("id") == "V_SystemCommand"
        for v in ref.iterfind("io:StdSingleValueRef", NS)
        if v.get("value", "").isdigit()
    )

    return IODDDevice(
        vendor_name=identity.get("vendorName", ""),
        vendor_id=_int_attr(identity, "vendorId", "DeviceIdentity"),
        device_id=_int_attr(identity, "deviceId", "DeviceIdentity"),
        product_name=texts.get(device_name.get("textId", ""), "") if device_name is not None else "",
        product_id=variant.get("productId", "") if variant is not None else "",
        process_data_in=_read_process_data(
            _required(pd.find("io:ProcessDataIn", NS), "ProcessDataIn"), texts),
        process_data_out=_read_process_data(
            _required(pd.find("io:ProcessDataOut", NS), "ProcessDataOut"), texts),
        parameters=_read_parameters(function, texts),
        system_commands=system_commands,
        texts=texts,
    )
