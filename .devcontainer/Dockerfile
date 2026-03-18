FROM debian:bookworm-slim

# Avoid interactive prompts during package installation
ENV DEBIAN_FRONTEND=noninteractive

# Install essential build tools
RUN apt-get update && apt-get install -y \
    gcc \
    g++ \
    gdb \
    gdb-multiarch \
    make \
    cmake \
    git \
    curl \
    wget \
    vim \
    build-essential \
    gcc-arm-none-eabi \
    binutils-arm-none-eabi \
    gcc-avr \
    binutils-avr \
    avr-libc \
    avrdude \
    sdcc \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*
    
RUN apt-get update && apt-get install -y \
    iputils-ping \
    netcat-openbsd \   
    wget \ 
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    wget \
    libusb-1.0-0 \
    udev \
    && rm -rf /var/lib/apt/lists/*

#clone
RUN git clone https://github.com/google/googletest.git /usr/local/googletest
#build google test
RUN cd /usr/local/googletest && \
    mkdir build && cd build && \
    cmake .. -DBUILD_GMOCK=ON && \
    make && \
    make install

RUN mkdir -p /opt/SEGGER
RUN wget --post-data "accept_license_agreement=accepted" https://www.segger.com/downloads/jlink/JLink_Linux_x86_64.tgz
RUN tar zxvf JLink_Linux_x86_64.tgz --one-top-level=JLink --strip-components 1 -C /opt/SEGGER

# Set working directory
WORKDIR /workspace

# Default shell
CMD ["/bin/bash"]
