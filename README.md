# 🤖 Intelligent Urban Delivery Robot (AI Project)

## 📌 Overview

This project implements an **Intelligent Urban Delivery Robot** that navigates a 15×15 city grid to complete multiple package deliveries using different **AI search algorithms**.

The main goal is to compare how various algorithms perform in terms of:

* Path cost
* Execution time
* Nodes explored

---

## 🎯 Features

* 🚗 Simulated **15×15 city grid**
* 🏢 Obstacles (Buildings)
* 🚦 Traffic zones with higher cost
* 📦 Multiple delivery locations
* 🤖 Robot path animation (GUI)
* 📊 Performance comparison report
* ⚡ Multiple AI algorithms implemented

---

## 🧠 Algorithms Used

The project compares the following algorithms:

* **BFS (Breadth-First Search)**
  Finds shortest path in terms of steps (ignores cost)

* **DFS (Depth-First Search)**
  Explores deeply, not optimal

* **UCS (Uniform Cost Search)**
  Finds lowest cost path (optimal)

* **Greedy Best-First Search**
  Uses heuristic (fast but not always optimal)

* **A* Search**
  Combines cost + heuristic (optimal & efficient)

---

## 🏙️ Environment Details

* Grid Size: **15 × 15**
* Base Station: Center (7,7)
* Buildings: ~25% of grid
* Traffic Zones: ~15% of roads
* Deliveries: **5 random locations**

### Cell Types:

* Road (cost: 1–5)
* Traffic Zone (cost: 10–20)
* Building (blocked)
* Delivery Location
* Base Station

---

## ⚙️ How It Works

1. Grid is generated randomly
2. Delivery locations are placed
3. Each algorithm runs **one by one**
4. Robot completes all deliveries
5. GUI shows movement step-by-step
6. Final report compares all algorithms

---

## 📊 Performance Metrics

* ✅ Path Cost (total travel cost)
* ⏱️ Execution Time (ms)
* 🔍 Nodes Explored

---

## 🖥️ GUI Features

* Real-time grid visualization
* Robot movement animation
* Highlighted paths
* Delivery completion marking
* Final comparison report

---

## 🚀 How to Run

### 1. Clone the repository

```bash
git clone https://github.com/your-username/intelligent-delivery-robot-ai.git
```

### 2. Navigate to folder

```bash
cd intelligent-delivery-robot-ai
```

### 3. Run the project

```bash
python main.py
```

---

## 📁 Project Structure

```
├── main.py              # Main application (GUI + logic)
├── README.md           # Project documentation
```

---

## 🛠️ Technologies Used

* Python
* Tkinter (GUI)
* Data Structures (Queue, Stack, Heap)
* AI Search Algorithms

---

## 📌 Learning Outcomes

* Understanding of search algorithms
* Pathfinding in grid environments
* Trade-offs between cost and speed
* GUI-based simulation design

---

## 📸 Output

* Animated robot delivering packages
* Comparison report of all algorithms

---

## 👨‍💻 Author

**Hamza Afzaal**
Roll No: 24F-0698
Course: Artificial Intelligence (AL-2002)
FAST-NUCES CFD Campus

---

## 📃 License

This project is for **educational purposes only**.
