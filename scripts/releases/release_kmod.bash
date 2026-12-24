#!/bin/bash
set -eux

# Preparation example:
#   export DEBEMAIL="sykwer@gmail.com"
#   export DEBFULLNAME="Takahiro Ishikawa-Aso"
if [ -z "${DEBEMAIL:-}" ] || [ -z "${DEBFULLNAME:-}" ]; then
  echo "Error: Please set DEBEMAIL and DEBFULLNAME environment variables to match your GPG key identity."
  exit 1
fi

if ! command -v dput &> /dev/null; then
  echo "Error: dput is not installed. Install it with: sudo apt install dput"
  exit 1
fi

if ! command -v backportpackage &> /dev/null; then
  echo "Error: backportpackage is not installed. Install it with: sudo apt install ubuntu-dev-tools"
  exit 1
fi

VERSION="3.0.0"
RELEASE=$(dpkg-parsechangelog -l agnocast_kmod/debian/changelog -S Version | cut -d'-' -f2)

CHANGES_FILE="agnocast-kmod-v${VERSION}_${VERSION}-${RELEASE}_source.changes"
DSC_FILE="agnocast-kmod-v${VERSION}_${VERSION}-${RELEASE}.dsc"

# Safety check: ensure dh-dkms is in the .dsc
if ! grep -q "dh-dkms" "${DSC_FILE}"; then
  echo "Error: dh-dkms not found in ${DSC_FILE}. Build-Depends may be incorrect."
  exit 1
fi

if ! grep -qx "Distribution: resolute" "${CHANGES_FILE}"; then
  echo "Error: ${CHANGES_FILE} must target resolute."
  exit 1
fi

dput ppa:t4-system-software/agnocast "${CHANGES_FILE}"
backportpackage -u ppa:t4-system-software/agnocast -d jammy -d noble "${DSC_FILE}" -y
