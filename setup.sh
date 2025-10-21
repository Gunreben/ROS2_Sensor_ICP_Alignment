#!/bin/bash
# Setup script for LiDAR-Camera calibration tool

echo "=========================================="
echo "LiDAR-Camera Calibration Setup"
echo "=========================================="
echo ""

# Check Python version
python_version=$(python3 --version 2>&1 | awk '{print $2}')
echo "Python version: $python_version"

# Create virtual environment (optional but recommended)
read -p "Create a virtual environment? (y/n) " -n 1 -r
echo
if [[ $REPLY =~ ^[Yy]$ ]]
then
    echo "Creating virtual environment..."
    python3 -m venv venv
    source venv/bin/activate
    echo "Virtual environment activated"
fi

# Install dependencies
echo ""
echo "Installing dependencies..."
pip install --upgrade pip
pip install -r requirements.txt

echo ""
echo "=========================================="
echo "Setup complete!"
echo "=========================================="
echo ""
echo "Next steps:"
echo "1. Edit config.yaml with your bag file path and topic names"
echo "2. Run: python main.py"
echo ""
echo "For more information, see README.md"
echo ""

if [[ $REPLY =~ ^[Yy]$ ]]
then
    echo "Note: Virtual environment is activated. To activate it later:"
    echo "  source venv/bin/activate"
    echo ""
fi

