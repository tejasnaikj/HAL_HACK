# 🛩️ HAL_HACK — Digital Twin of Bendix RSA Fuel Injection System

Welcome to **HAL_HACK**, a real-time **Digital Twin simulation** of the **Bendix RSA Fuel Injection System** used in helicopters.  
This project uses **Blender** for 3D modeling, **Three.js** for rendering, and **Vite** as the development and production build tool.

---

## 📁 Repository Structure

```text
HAL_HACK/
├── public/
│   └── Main_model.glb   # 3D model (from Blender)
├── index.html           # Entry point
├── main.js              # Three.js simulation logic
├── package.json         # Dependencies & Vite scripts
├── .gitignore
└── README.md            # Project documentation
```

---

## ⚙️ Installation & Setup

Follow these steps to set up and run the project locally:

```bash
git clone https://github.com/tejasnaikj/HAL_HACK.git
cd HAL_HACK
npm install
npm run dev
```

Open `http://localhost:5173/`.

## 🚀 Production Build & Vercel Deployment

```bash
npm run build
npm run preview
```

For Vercel, select **Vite** (auto-detected from `package.json`), with build command `npm run build` and output directory `dist`.
