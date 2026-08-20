#!/bin/bash
echo "Initializing Git repository and preparing to push..."

# Make sure we are in the workspace root
cd "$(dirname "$0")"

# Initialize git if not already
if [ ! -d ".git" ]; then
    git init
    echo "Initialized empty Git repository."
fi

# Add files (ignores build/ install/ log/ via .gitignore)
git add .
git commit -m "Initial commit: AgroSpot 4-wheel simulation with multi-lane auto-navigation"

echo "==================================================================="
echo "Repository is ready! To push to GitHub, follow these steps:"
echo "1. Go to https://github.com/new and create an empty repository (do NOT add a README or .gitignore)."
echo "2. Copy the repository URL (e.g., https://github.com/YourUsername/AgroSpot.git)"
echo "3. Run the following commands here:"
echo ""
echo "   git branch -M main"
echo "   git remote add origin <YOUR-REPO-URL>"
echo "   git push -u origin main"
echo "==================================================================="
