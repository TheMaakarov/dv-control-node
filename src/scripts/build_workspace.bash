#!/usr/bin/env bash

local force=0

# Verificar si el directorio actual parece ser un workspace de ROS2
if [[ ! -d "src" ]]; then
    echo "❌ This directory doesn't seem like a ROS2 workspace (no 'src/' directory found)."
    return 1
fi

# Parsear argumentos
for arg in "$@"; do
    case "$arg" in
        -f|--force)
            force=1
            ;;
        *)
            echo "Usage: ws_build [-f|--force]"
            return 1
            ;;
    esac
done

# Si se solicitó limpieza forzada
if [[ "$force" -eq 1 ]]; then
    echo "🧹 Cleaning build/, install/ and log/..."
    rm -rf build/ install/ log/
fi

# Construir y cargar entorno
echo "🚧 Building workspace..."
colcon build --symlink-install
if [[ $? -ne 0 ]]; then
    echo "❌ Build failed."
    return 1
fi

source install/setup.bash
echo "✅ Environment loaded."