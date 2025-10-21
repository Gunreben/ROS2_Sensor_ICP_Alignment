#!/bin/bash
# Quick activation script for the virtual environment
# Usage: source activate_venv.sh

source venv/bin/activate
echo "✓ Virtual environment activated"
echo "Python: $(which python)"
echo "You can now run: python main.py"

