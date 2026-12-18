import hashlib
import io
import json
import urllib.error
import urllib.request

import lfs
import pytest


class Response(io.BytesIO):
  def __init__(self, data, headers=None):
    super().__init__(data)
    self.headers = headers or {}

  def __enter__(self):
    return self

  def __exit__(self, *_args):
    self.close()


def test_gitlab_batch_uses_git_lfs_protocol_and_branch(monkeypatch):
  oid = "a" * 64
  request_data = {}
  monkeypatch.setattr(lfs, "git_lfs_batch_url", lambda: "https://gitlab.com/iXcess/openpilot-lfs.git/info/lfs/objects/batch")
  monkeypatch.setattr(lfs, "git", lambda *args, **_kwargs: b"refs/heads/bumpbump")

  def urlopen(request, timeout):
    request_data["request"] = request
    request_data["timeout"] = timeout
    return Response(json.dumps({"objects": [{"oid": oid, "size": 3, "actions": {"download": {"href": "https://gitlab.com/download"}}}]}).encode())

  monkeypatch.setattr(lfs, "urlopen_gitlab", urlopen)
  result = lfs.gitlab_batch({oid: 3})

  payload = json.loads(request_data["request"].data)
  assert payload["operation"] == "download"
  assert payload["ref"] == {"name": "refs/heads/bumpbump"}
  assert payload["objects"] == [{"oid": oid, "size": 3}]
  assert request_data["request"].get_header("Accept") == lfs.LFS_MEDIA_TYPE
  assert request_data["timeout"] == 30
  assert result[oid]["actions"]["download"]["href"] == "https://gitlab.com/download"


def test_gitlab_batch_caps_response_size(monkeypatch):
  monkeypatch.setattr(lfs, "git_lfs_batch_url", lambda: "https://gitlab.com/project/info/lfs/objects/batch")
  monkeypatch.setattr(lfs, "git", lambda *args, **_kwargs: b"refs/heads/bumpbump")
  monkeypatch.setattr(lfs, "MAX_LFS_BATCH_RESPONSE_SIZE", 4)
  monkeypatch.setattr(lfs, "urlopen_gitlab", lambda *_args, **_kwargs: Response(b"12345"))
  with pytest.raises(RuntimeError, match="batch response exceeds size limit"):
    lfs.gitlab_batch({"a" * 64: 1})


def test_download_gitlab_uses_batch_action(monkeypatch, tmp_path):
  oid = hashlib.sha256(b"payload").hexdigest()
  batch_calls = []
  monkeypatch.setattr(lfs, "gitlab_batch", lambda objects: batch_calls.append(objects) or {
    oid: {"oid": oid, "size": 7, "actions": {"download": {"href": "https://gitlab.com/object", "header": {"X-Test": "value"}}}},
  })
  opened = []

  def urlopen(request, timeout):
    opened.append((request, timeout))
    return Response(b"payload")

  monkeypatch.setattr(lfs, "urlopen_gitlab", urlopen)
  target = tmp_path / "object"
  lfs.download_gitlab(oid, 7, target)

  assert batch_calls == [{oid: 7}]
  assert opened[0][0].full_url == "https://gitlab.com/object"
  assert opened[0][0].get_header("X-test") == "value"
  assert opened[0][1] == 60
  assert target.read_bytes() == b"payload"


def test_download_gitlab_rejects_untrusted_action_url(monkeypatch, tmp_path):
  oid = "a" * 64
  monkeypatch.setattr(lfs, "gitlab_batch", lambda _objects: {
    oid: {"oid": oid, "size": 7, "actions": {"download": {"href": "https://attacker.example/object"}}},
  })
  monkeypatch.setattr(lfs, "urlopen_gitlab", lambda *_args, **_kwargs: pytest.fail("should reject before opening URL"))
  with pytest.raises(RuntimeError, match="untrusted download action URL"):
    lfs.download_gitlab(oid, 7, tmp_path / "object")


def test_download_gitlab_rejects_oversized_response(monkeypatch, tmp_path):
  oid = "a" * 64
  monkeypatch.setattr(lfs, "gitlab_batch", lambda _objects: {
    oid: {"oid": oid, "size": 7, "actions": {"download": {"href": "https://gitlab.com/object"}}},
  })
  monkeypatch.setattr(lfs, "urlopen_gitlab", lambda *_args, **_kwargs: Response(b"payload!"))
  with pytest.raises(RuntimeError, match="exceeded declared size"):
    lfs.download_gitlab(oid, 7, tmp_path / "object")


@pytest.mark.parametrize("url", ["http://gitlab.com/object", "https://evil.example/object", "https://user@gitlab.com/object"])
def test_gitlab_redirect_handler_rejects_untrusted_target(url):
  handler = lfs.GitLabRedirectHandler()
  request = urllib.request.Request("https://gitlab.com/object")
  with pytest.raises(urllib.error.HTTPError, match="untrusted Git LFS redirect"):
    handler.redirect_request(request, None, 302, "Found", {}, url)


def test_download_one_falls_back_for_missing_hf_object_and_verifies(monkeypatch, tmp_path):
  payload = b"gitlab payload"
  oid = hashlib.sha256(payload).hexdigest()
  monkeypatch.setattr(lfs, "STORE", tmp_path / "objects")
  monkeypatch.setattr(lfs, "GIT_DIR", tmp_path / "git")
  monkeypatch.setattr(lfs, "git_lfs_batch_url", lambda: "https://gitlab.com/iXcess/openpilot-lfs.git/info/lfs/objects/batch")

  def missing_from_hf(_oid, _size, _path):
    raise urllib.error.HTTPError("https://huggingface.co/object", 404, "missing", {}, None)

  def from_gitlab(_oid, _size, path):
    path.write_bytes(payload)

  monkeypatch.setattr(lfs, "download_http", missing_from_hf)
  monkeypatch.setattr(lfs, "download_gitlab", from_gitlab)
  result = lfs.download_one(oid, len(payload))

  assert result.read_bytes() == payload
  assert result.name == oid
