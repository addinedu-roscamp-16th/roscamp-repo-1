"""Colab CLI 0.8.1 adapter for the Public API quota project."""
import os
from colab_cli import common
from colab_cli.cli import main
from requests.adapters import HTTPAdapter


class Quota(HTTPAdapter):
    def add_headers(self, request, **kwargs):
        super().add_headers(request, **kwargs)
        request.headers.setdefault("x-goog-user-project", os.environ["GOOGLE_CLOUD_QUOTA_PROJECT"])


original = common.get_credentials


def session(*args, **kwargs):
    path = os.environ.get("FRYBOT_ACCESS_FILE")
    if path:
        from google.auth.transport.requests import AuthorizedSession
        from google.oauth2.credentials import Credentials
        with open(path, encoding="utf8") as stream:
            token = stream.read(16384).strip()
        if not token:
            raise ValueError("empty credential")
        client = AuthorizedSession(Credentials(token=token))
    else:
        client = original(*args, **kwargs)
    client.mount("https://colaboratory.googleapis.com/", Quota())
    return client


if __name__ == "__main__":
    common.get_credentials = session
    main()
