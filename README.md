# Coaxial Cylindrical Alkaline Electrolyzer

**ELE271 Automatic Control Systems Project**

Complete project repository for the Coaxial Cylindrical Alkaline Water Electrolyzer (ESP32 IoT/SCADA firmware, Firebase Realtime Dashboard, electrical schematics, and mechanical CAD).

## Prepared By

| # | Name | Student ID |
| :-: | :--- | :---: |
| 1 | Abdelrahman Tarek Mohamed | `105284` |
| 2 | Ahmed Abdel Raouf Emam | `105341` |
| 3 | Ahmed Ahmed Abdelfattah | `108622` |
| 4 | Ahmed Osama Abdelkhaleq | `104305` |
| 5 | Hasnaa Eid Abd El-Qawy Abd El-Wahab | `107981` |
| 6 | Malak Sayed Abdallah Ahmed | `105275` |
| 7 | Mazen Taha Khalil | `108398` |
| 8 | Mohamed Ibrahim Ibrahim Ali | `106860` |
| 9 | Mohamed Samy Awad | `105032` |
| 10 | Mohamed Taha Mohamed | `105368` |
| 11 | Mostafa Faraag Elsayed | `105767` |
| 12 | Radwa Khaled Eldesouky Barakat | `105699` |
| 13 | Toqa Haitham Badawy | `107764` |
| 14 | Yousef Ahmed Awad | `105687` |
| 15 | Yousef Mohamed Wahby | `105317` |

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
3. **Live SCADA Dashboard:** https://clyndrical-electrolyzer.web.app
