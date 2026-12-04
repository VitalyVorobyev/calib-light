#!/bin/sh
set -eu

REPO="VitalyVorobyev/calib-light"
VERSION="${CALIB_LIGHT_VERSION:-latest}"
INSTALL_DIR="${CALIB_LIGHT_INSTALL_DIR:-$HOME/.local/bin}"

OS="$(uname -s)"
ARCH="$(uname -m)"

case "$OS" in
  Darwin)
    PLATFORM="apple-darwin"
    ;;
  Linux)
    PLATFORM="unknown-linux-gnu"
    ;;
  *)
    echo "Unsupported OS: $OS" >&2
    exit 1
    ;;
esac

case "$ARCH" in
  arm64|aarch64)
    RUST_ARCH="aarch64"
    ;;
  x86_64|amd64)
    RUST_ARCH="x86_64"
    ;;
  *)
    echo "Unsupported architecture: $ARCH" >&2
    exit 1
    ;;
esac

TARGET="${RUST_ARCH}-${PLATFORM}"

if [ "$VERSION" = "latest" ]; then
  LATEST_URL="$(curl -fsSLI -o /dev/null -w '%{url_effective}' "https://github.com/${REPO}/releases/latest")"
  TAG="${LATEST_URL##*/}"
else
  case "$VERSION" in
    v*) TAG="$VERSION" ;;
    *) TAG="v${VERSION}" ;;
  esac
fi

if [ -z "$TAG" ] || [ "$TAG" = "latest" ]; then
  echo "Failed to resolve CalibLight release tag." >&2
  exit 1
fi

ARCHIVE="calib-light-${TAG}-${TARGET}.tar.gz"
BASE_URL="https://github.com/${REPO}/releases/download/${TAG}"

TMPDIR_PATH="$(mktemp -d)"
trap 'rm -rf "$TMPDIR_PATH"' EXIT

echo "Downloading CalibLight ${TAG} (${TARGET})..."
curl -fsSL "${BASE_URL}/${ARCHIVE}" -o "${TMPDIR_PATH}/${ARCHIVE}"
curl -fsSL "${BASE_URL}/SHA256SUMS.txt" -o "${TMPDIR_PATH}/SHA256SUMS.txt"

EXPECTED_SHA="$(grep " ${ARCHIVE}\$" "${TMPDIR_PATH}/SHA256SUMS.txt" | awk '{print $1}')"
if [ -z "$EXPECTED_SHA" ]; then
  echo "Warning: ${ARCHIVE} checksum not found in SHA256SUMS.txt; skipping check." >&2
else
  if command -v sha256sum >/dev/null 2>&1; then
    ACTUAL_SHA="$(sha256sum "${TMPDIR_PATH}/${ARCHIVE}" | awk '{print $1}')"
  elif command -v shasum >/dev/null 2>&1; then
    ACTUAL_SHA="$(shasum -a 256 "${TMPDIR_PATH}/${ARCHIVE}" | awk '{print $1}')"
  else
    echo "No sha256sum or shasum tool found to verify download." >&2
    exit 1
  fi
  if [ "$EXPECTED_SHA" != "$ACTUAL_SHA" ]; then
    echo "SHA-256 checksum mismatch for ${ARCHIVE}!" >&2
    echo "Expected: ${EXPECTED_SHA}" >&2
    echo "Actual:   ${ACTUAL_SHA}" >&2
    exit 1
  fi
  echo "Verified SHA-256 checksum."
fi

mkdir -p "$INSTALL_DIR"
tar -xzf "${TMPDIR_PATH}/${ARCHIVE}" -C "${TMPDIR_PATH}"
install -m 755 "${TMPDIR_PATH}/calib-light-server" "${INSTALL_DIR}/calib-light-server"
install -m 755 "${TMPDIR_PATH}/calib-light" "${INSTALL_DIR}/calib-light"

echo ""
echo "Installed CalibLight ${TAG} to ${INSTALL_DIR}:"
echo "  - ${INSTALL_DIR}/calib-light-server"
echo "  - ${INSTALL_DIR}/calib-light"

case ":${PATH}:" in
  *":${INSTALL_DIR}:"*) ;;
  *)
    echo ""
    echo "Add ${INSTALL_DIR} to your PATH:"
    echo "  export PATH=\"${INSTALL_DIR}:\$PATH\""
    ;;
esac

echo ""
echo "Launch CalibLight Studio in your browser:"
echo "  ${INSTALL_DIR}/calib-light-server --open"
