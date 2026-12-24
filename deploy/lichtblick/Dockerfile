# The source build happens outside Docker. This keeps the runtime image identical to the
# official Lichtblick image and replaces only its compiled web assets.
FROM ghcr.io/lichtblick-suite/lichtblick@sha256:14455ed327f11a59eaf4cd0626f54c0b63322a81e8b9397a13617f34dbeac2c9

WORKDIR /src
COPY . /src
