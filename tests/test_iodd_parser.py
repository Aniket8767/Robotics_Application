"""Tests for the IODD parser, using the real TwoGrip TG-200 file."""

import pytest

from robotics_app.iodd_parser import AccessDeniedError, IODDError, load_iodd


def test_device_identity(device):
    assert device.vendor_id == 999
    assert device.device_id == 5001
    assert device.product_id == "TG-200"
    assert device.product_name == "TwoGrip TG-200"


def test_process_data_out_offsets_come_from_xml(device):
    out = device.process_data_out
    assert out.bit_length == 8
    assert out.fields["CmdClose"].bit_offset == 0
    assert out.fields["CmdClose"].subindex == 1
    assert out.fields["CmdOpen"].bit_offset == 1
    assert out.fields["CmdOpen"].subindex == 2
    assert out.fields["CmdOpen"].label == "Command: Open Gripper"


def test_process_data_in_offsets_come_from_xml(device):
    pin = device.process_data_in
    assert {n: f.bit_offset for n, f in pin.fields.items()} == {
        "PartGripped": 0, "GripperOpen": 1, "GripperClosed": 2}


def test_encode_and_decode_round_trip(device):
    out = device.process_data_out
    assert out.encode({"CmdClose": 1, "CmdOpen": 0}) == 0b01
    assert out.encode({"CmdClose": 0, "CmdOpen": 1}) == 0b10
    assert out.decode(0b11) == {"CmdClose": 1, "CmdOpen": 1}
    assert device.process_data_in.decode(0b100) == {
        "PartGripped": 0, "GripperOpen": 0, "GripperClosed": 1}


def test_encode_rejects_unknown_signal(device):
    with pytest.raises(KeyError):
        device.process_data_out.encode({"CmdExplode": 1})


def test_decode_rejects_value_too_large(device):
    with pytest.raises(ValueError):
        device.process_data_in.decode(256)


def test_gripping_force_parameter(device):
    p = device.find_parameter("GrippingForce")
    assert (p.index, p.access, p.default, p.bit_length) == (64, "rw", 50, 8)
    assert device.find_parameter(64) is p
    assert device.find_parameter("64") is p
    assert p.validate_write(80) == 80
    with pytest.raises(ValueError):
        p.validate_write(256)          # does not fit in 8 bits
    with pytest.raises(ValueError):
        p.validate_write("abc")


def test_cycle_counter_is_read_only(device):
    p = device.find_parameter(65)
    assert p.name == "CycleCounter"
    assert p.access == "ro"
    assert p.bit_length == 32
    with pytest.raises(AccessDeniedError):
        p.validate_write(0)


def test_system_command_values_from_xml(device):
    assert device.system_commands == (130,)


def test_parser_uses_xml_not_hardcoded_values(tmp_path, device):
    """Swap two bit offsets in a copy of the XML: the parser must follow the file."""
    from tests.conftest import IODD_PATH
    xml = IODD_PATH.read_text(encoding="utf-8")
    xml = xml.replace('subindex="1" bitOffset="0">\n                <SimpleDatatype xsi:type="BooleanT" />\n                <Name textId="TI_CmdClose" />',
                      'subindex="1" bitOffset="5">\n                <SimpleDatatype xsi:type="BooleanT" />\n                <Name textId="TI_CmdClose" />')
    xml = xml.replace('index="64"', 'index="70"')
    changed = tmp_path / "changed.xml"
    changed.write_text(xml, encoding="utf-8")
    other = load_iodd(changed)
    assert other.process_data_out.fields["CmdClose"].bit_offset == 5
    assert other.find_parameter("GrippingForce").index == 70


def test_missing_file_gives_clear_error(tmp_path):
    with pytest.raises(IODDError, match="not found"):
        load_iodd(tmp_path / "nope.xml")


def test_broken_xml_gives_clear_error(tmp_path):
    bad = tmp_path / "bad.xml"
    bad.write_text("<IODevice><unclosed>", encoding="utf-8")
    with pytest.raises(IODDError, match="not valid XML"):
        load_iodd(bad)


def test_require_signals(device):
    device.require_signals(["PartGripped"], ["CmdOpen"])
    with pytest.raises(IODDError):
        device.require_signals(["Temperature"], [])
