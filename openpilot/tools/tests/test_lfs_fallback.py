import hashlib
import io
import json
import urllib.error
import urllib.request

import lfs


class Response(io.BytesIO):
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

  monkeypatch.setattr(lfs.urllib.request, "urlopen", urlopen)
  result = lfs.gitlab_batch({oid: 3})

  payload = json.loads(request_data["request"].data)
  assert payload["operation"] == "download"
  assert payload["ref"] == {"name": "refs/heads/bumpbump"}
  assert payload["objects"] == [{"oid": oid, "size": 3}]
  assert request_data["request"].get_header("Accept") == lfs.LFS_MEDIA_TYPE
  assert request_data["timeout"] == 30
  assert result[oid]["actions"]["download"]["href"] == "https://gitlab.com/download"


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

  monkeypatch.setattr(lfs.urllib.request, "urlopen", urlopen)
  target = tmp_path / "object"
  lfs.download_gitlab(oid, 7, target)

  assert batch_calls == [{oid: 7}]
  assert opened[0][0].full_url == "https://gitlab.com/object"
  assert opened[0][0].get_header("X-test") == "value"
  assert opened[0][1] == 60
  assert target.read_bytes() == b"payload"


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
