"""SROS2 が効いていなければ起動しない（security.py）。鍵束は sros2 で一時ディレクトリに作る。"""

from __future__ import annotations

import os
import shutil
import subprocess

import pytest

from hande_driver.security import ENCLAVE, enclave_of, governance_problem, security_problem, unsecured_problem

ENFORCED = {"ROS_SECURITY_ENABLE": "true", "ROS_SECURITY_STRATEGY": "Enforce"}


@pytest.fixture(scope="module")
def keystore(tmp_path_factory):
    if shutil.which("ros2") is None:
        pytest.skip("sros2 (ros2 security) is not on PATH")
    path = tmp_path_factory.mktemp("keystore") / "ks"
    subprocess.run(["ros2", "security", "create_keystore", str(path)], check=True, capture_output=True)
    subprocess.run(["ros2", "security", "create_enclave", str(path), ENCLAVE], check=True, capture_output=True)
    return str(path)


@pytest.mark.parametrize("value", ["True", "TRUE", "1", ""])
def test_security_enable_must_be_exactly_lowercase_true(value):
    env = {**ENFORCED, "ROS_SECURITY_ENABLE": value}
    assert "ROS_SECURITY_ENABLE" in (security_problem(env, []) or "")


def test_permissive_is_refused():
    env = {**ENFORCED, "ROS_SECURITY_STRATEGY": "Permissive"}
    assert "Enforce" in (security_problem(env, []) or "")


def test_a_keystore_is_required():
    assert "KEYSTORE" in (security_problem(ENFORCED, []) or "")


def test_the_enclave_comes_from_the_override_or_the_ros_args():
    assert enclave_of({"ROS_SECURITY_ENCLAVE_OVERRIDE": "/hande_driver"}, []) == "/hande_driver"
    assert enclave_of({}, ["x", "--ros-args", "-p", "a:=1", "--enclave", "/hande_driver"]) == "/hande_driver"
    assert enclave_of({}, ["x", "--ros-args", "-e", "/other"]) == "/other"
    # --ros-args の外の --enclave は ROS の引数ではない。
    assert enclave_of({}, ["x", "--enclave", "/hande_driver"]) == ""


def test_a_keystore_with_the_enclave_is_accepted(keystore):
    env = {**ENFORCED, "ROS_SECURITY_KEYSTORE": keystore, "ROS_SECURITY_ENCLAVE_OVERRIDE": ENCLAVE}
    assert security_problem(env, []) is None
    env = {**ENFORCED, "ROS_SECURITY_KEYSTORE": keystore}
    assert security_problem(env, ["hande_driver", "--ros-args", "--enclave", ENCLAVE]) is None


def test_another_enclave_is_refused(keystore):
    env = {**ENFORCED, "ROS_SECURITY_KEYSTORE": keystore, "ROS_SECURITY_ENCLAVE_OVERRIDE": "/arm_gateway"}
    assert "not /hande_driver" in (security_problem(env, []) or "")
    env = {**ENFORCED, "ROS_SECURITY_KEYSTORE": keystore}
    assert "(none)" in (security_problem(env, []) or "")


def test_a_keystore_without_the_enclave_is_refused(tmp_path):
    env = {**ENFORCED, "ROS_SECURITY_KEYSTORE": str(tmp_path), "ROS_SECURITY_ENCLAVE_OVERRIDE": ENCLAVE}
    assert "no cert.pem for enclave /hande_driver" in (security_problem(env, []) or "")


def test_a_tampered_permissions_file_is_refused(keystore, tmp_path):
    copy = tmp_path / "ks"
    shutil.copytree(keystore, copy)
    signed = copy / "enclaves" / "hande_driver" / "permissions.p7s"
    signed.write_text(signed.read_text().replace("rt/", "rx/", 1))
    env = {**ENFORCED, "ROS_SECURITY_KEYSTORE": str(copy), "ROS_SECURITY_ENCLAVE_OVERRIDE": ENCLAVE}
    assert "do not verify" in (security_problem(env, []) or "")


def test_a_governance_that_lets_strangers_in_is_refused():
    xml = """<dds><domain_access_rules><domain_rule><domains><id_range><min>0</min></id_range></domains>
    <allow_unauthenticated_participants>true</allow_unauthenticated_participants>
    <enable_join_access_control>true</enable_join_access_control>
    <rtps_protection_kind>SIGN</rtps_protection_kind>
    <topic_access_rules><topic_rule><topic_expression>*</topic_expression>
    <enable_write_access_control>true</enable_write_access_control></topic_rule></topic_access_rules>
    </domain_rule></domain_access_rules></dds>"""
    assert "unauthenticated" in (governance_problem(xml, 0) or "")
    assert governance_problem(xml.replace(">true</allow", ">false</allow"), 0) is None
    assert "protect the messages" in (governance_problem(
        xml.replace(">true</allow", ">false</allow").replace("SIGN", "NONE"), 0) or "")
    assert "writing" in (governance_problem(
        xml.replace(">true</allow", ">false</allow").replace(
            "<enable_write_access_control>true", "<enable_write_access_control>false"), 0) or "")


@pytest.mark.parametrize("host,allowed", [("127.0.0.1", True), ("::1", True), ("192.0.2.10", False),
                                          ("localhost", False), ("0.0.0.0", False), ("", False)])
def test_unsecured_is_only_for_this_computer(host, allowed):
    assert (unsecured_problem(host) is None) is allowed
