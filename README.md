# Cylindrical Electrolyzer System

Complete project repository for the Cylindrical Concentric-Electrode Water Electrolyzer.

## Repository Structure

- `code/` — ESP32 firmware (`ElectrolyzerFirebase`), Firebase Web SCADA dashboard (`public/`), and Realtime Database security rules (`database.rules.json`).
- `circuit/` — Electrical schematics, wiring diagrams, and BOM.
- `solidworks/` — 3D CAD models, mechanical drawings, and CNC files.

## Quick Setup (Code)
1. Copy `code/firmware/ElectrolyzerFirebase/cloud_config.example.h` to `cloud_config.h` and fill in your Wi-Fi & Firebase credentials (ignored by `.gitignore`).
2. Deploy Hosting & RTDB rules from `code/`:
   ```bash
   firebase deploy --project electrolyzer-e3fcf --only database,hosting
   ```
Team:
1- Yousef Ahmed Awad
2- Mohammed Ibrahim Ibrahim 
