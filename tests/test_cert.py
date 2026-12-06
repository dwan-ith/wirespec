import copy
import hashlib

from wirespec import certcheck, compiler


def _sha(words):
    return hashlib.sha256("\n".join(f"{w:06x}" for w in words).encode()).hexdigest()


def test_uart_certificate_passes():
    comp = compiler.compile_file("examples/uart_tx.ws")
    cert = comp.certificate()
    result = certcheck.check_certificate(cert)
    assert result.ok, result.errors
    assert len(result.checks) > 10


def test_changed_target_word_is_rejected():
    comp = compiler.compile_file("examples/uart_tx.ws")
    cert = comp.certificate()
    words = list(cert["words"])
    # Event 0's LI r6,T is at pc 9.
    op, rd, rs, imm = __import__("wirespec").isa.decode(words[9])
    words[9] = __import__("wirespec").isa.encode(op, rd=rd, imm=10)
    cert["words"] = words
    cert["sha256"] = _sha(words)
    result = certcheck.check_certificate(cert)
    assert not result.ok
    assert any("immediate" in error for error in result.errors)


def test_changed_setp_shadow_is_rejected():
    comp = compiler.compile_file("examples/uart_tx.ws")
    cert = comp.certificate()
    words = list(cert["words"])
    pc = cert["events"][0]["pc"]
    words[pc] ^= 0x01
    cert["words"] = words
    cert["sha256"] = _sha(words)
    result = certcheck.check_certificate(cert)
    assert not result.ok
    assert any("shadow" in error for error in result.errors)


def test_contract_that_the_frame_cannot_satisfy_is_rejected():
    comp = compiler.compile_file("examples/uart_tx.ws")
    cert = comp.certificate()
    bad = copy.deepcopy(cert)
    bad["rules"][0]["win_min"] = 1
    bad["rules"][0]["win_max"] = 2
    result = certcheck.check_certificate(bad)
    assert not result.ok
    assert any("satisfiable" in error or "no adjacent" in error for error in result.errors)
