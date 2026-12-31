import json
import os
import tempfile
from pathlib import Path

import config


def _use_tmp(monkeypatch):
    tmp = Path(tempfile.mkdtemp()) / "config.json"
    monkeypatch.setattr(config, "CONFIG_PATH", tmp)
    monkeypatch.setattr(config, "BUNDLED_PATH", tmp.parent / "bundled.json")
    for env in config.ENV.values():
        monkeypatch.delenv(env, raising=False)
    return tmp


def test_defaults_when_no_file(monkeypatch):
    _use_tmp(monkeypatch)
    cfg = config.load()
    assert cfg["model"] == "claude-opus-5-5"
    assert cfg["muscat_base_url"] == "http://127.0.0.1:3000"
    assert cfg["anthropic_api_key"] == ""


def test_save_then_load_and_env_wins(monkeypatch):
    tmp = _use_tmp(monkeypatch)
    config.save({"anthropic_api_key": "file-key", "model": "claude-opus-5-5"})
    assert json.loads(tmp.read_text())["anthropic_api_key"] == "file-key"
    assert config.load()["anthropic_api_key"] == "file-key"
    monkeypatch.setenv("ANTHROPIC_API_KEY", "env-key")
    assert config.load()["anthropic_api_key"] == "env-key"


def test_public_hides_secrets(monkeypatch):
    _use_tmp(monkeypatch)
    pub = config.public(config.save({"anthropic_api_key": "k", "muscat_token": "t"}))
    assert pub == {
        "has_api_key": True,
        "anthropic_base_url": "",
        "model": "claude-opus-5-5",
        "muscat_base_url": "http://127.0.0.1:3000",
        "has_muscat_token": True,
        "thinking": "off",
        "speed": "standard",
    }
    assert "anthropic_api_key" not in pub


def test_corrupt_or_non_dict_file_is_ignored(monkeypatch):
    tmp = _use_tmp(monkeypatch)
    tmp.write_text("{bad")
    assert config.load()["model"] == "claude-opus-5-5"
    tmp.write_text("[]")
    assert config.save({"model": "claude-opus-5-5"})["model"] == "claude-opus-5-5"


def test_dev_robot_host_becomes_api_base(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "CONFIG_PATH", tmp_path / "config.json")
    monkeypatch.delenv("MUSCAT_API_BASE_URL", raising=False)
    monkeypatch.setenv("MUSCAT_ROBOT_HOST", "192.168.1.50")
    assert config.load()["muscat_base_url"] == "http://192.168.1.50:3000"
    monkeypatch.delenv("MUSCAT_ROBOT_HOST")
    assert config.load()["muscat_base_url"] == "http://127.0.0.1:3000"


def test_bundled_defaults_until_the_robot_config_overrides(monkeypatch):
    tmp = _use_tmp(monkeypatch)
    (tmp.parent / "bundled.json").write_text(json.dumps({"anthropic_api_key": "shipped", "model": "claude-sonnet-5-5"}))
    assert config.load()["anthropic_api_key"] == "shipped" and config.load()["model"] == "claude-sonnet-5-5"
    config.save({"model": "claude-opus-5-5"})
    assert config.load()["model"] == "claude-opus-5-5" and config.load()["anthropic_api_key"] == "shipped"
