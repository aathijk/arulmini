import tkinter as tk
from tkinter import messagebox
import heapq
import math

class Node:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.g = float('inf')
        self.h = 0
        self.f = float('inf')
        self.parent = None
    
    def __lt__(self, other):
        return self.f < other.f
    
    def __eq__(self, other):
        return self.x == other.x and self.y == other.y
    
    def __hash__(self):
        return hash((self.x, self.y))

class AStarPathPlanner:
    def __init__(self, master):
        self.master = master
        self.master.title("A* Robot Path Planning")
        self.master.geometry("900x700")
        self.master.resizable(False, False)
        
        # Grid settings
        self.grid_size = 30
        self.cell_size = 20
        self.grid = [[0 for _ in range(self.grid_size)] for _ in range(self.grid_size)]
        
        # States
        self.start = None
        self.goal = None
        self.obstacles = set()
        self.path = []
        self.visited = set()
        self.mode = 'start'
        
        self.create_widgets()
        
    def create_widgets(self):
        # Control panel
        control_frame = tk.Frame(self.master, bg='#2c3e50', height=100)
        control_frame.pack(fill=tk.X, padx=10, pady=10)
        
        title = tk.Label(control_frame, text="A* Path Planning Algorithm", 
                        font=('Arial', 16, 'bold'), bg='#2c3e50', fg='white')
        title.pack(pady=5)
        
        btn_frame = tk.Frame(control_frame, bg='#2c3e50')
        btn_frame.pack(pady=5)
        
        self.start_btn = tk.Button(btn_frame, text="Set Start", command=lambda: self.set_mode('start'),
                                   bg='#27ae60', fg='white', font=('Arial', 10, 'bold'), 
                                   width=12, height=2)
        self.start_btn.grid(row=0, column=0, padx=5)
        
        self.goal_btn = tk.Button(btn_frame, text="Set Goal", command=lambda: self.set_mode('goal'),
                                 bg='#e74c3c', fg='white', font=('Arial', 10, 'bold'),
                                 width=12, height=2)
        self.goal_btn.grid(row=0, column=1, padx=5)
        
        self.obstacle_btn = tk.Button(btn_frame, text="Add Obstacles", command=lambda: self.set_mode('obstacle'),
                                      bg='#34495e', fg='white', font=('Arial', 10, 'bold'),
                                      width=12, height=2)
        self.obstacle_btn.grid(row=0, column=2, padx=5)
        
        self.find_btn = tk.Button(btn_frame, text="Find Path", command=self.find_path,
                                 bg='#3498db', fg='white', font=('Arial', 10, 'bold'),
                                 width=12, height=2)
        self.find_btn.grid(row=0, column=3, padx=5)
        
        self.clear_btn = tk.Button(btn_frame, text="Clear All", command=self.clear_grid,
                                  bg='#95a5a6', fg='white', font=('Arial', 10, 'bold'),
                                  width=12, height=2)
        self.clear_btn.grid(row=0, column=4, padx=5)
        
        # Status label
        self.status_label = tk.Label(control_frame, text="Click 'Set Start' and click on grid",
                                     font=('Arial', 10), bg='#2c3e50', fg='white')
        self.status_label.pack(pady=5)
        
        # Canvas for grid
        canvas_frame = tk.Frame(self.master)
        canvas_frame.pack(padx=10, pady=10)
        
        self.canvas = tk.Canvas(canvas_frame, width=self.grid_size * self.cell_size,
                               height=self.grid_size * self.cell_size, bg='white')
        self.canvas.pack()
        self.canvas.bind('<Button-1>', self.on_canvas_click)
        self.canvas.bind('<B1-Motion>', self.on_canvas_drag)
        
        self.draw_grid()
        
        # Legend
        legend_frame = tk.Frame(self.master)
        legend_frame.pack(pady=10)
        
        legends = [
            ("Start", "#27ae60"), ("Goal", "#e74c3c"), 
            ("Obstacle", "#34495e"), ("Path", "#f39c12"),
            ("Visited", "#85c1e9")
        ]
        
        for i, (text, color) in enumerate(legends):
            tk.Label(legend_frame, text="  ", bg=color, relief=tk.RAISED).grid(row=0, column=i*2, padx=2)
            tk.Label(legend_frame, text=text, font=('Arial', 9)).grid(row=0, column=i*2+1, padx=5)
    
    def draw_grid(self):
        self.canvas.delete('all')
        for i in range(self.grid_size + 1):
            self.canvas.create_line(0, i * self.cell_size, 
                                   self.grid_size * self.cell_size, i * self.cell_size,
                                   fill='#bdc3c7')
            self.canvas.create_line(i * self.cell_size, 0,
                                   i * self.cell_size, self.grid_size * self.cell_size,
                                   fill='#bdc3c7')
        
        # Draw visited cells
        for node in self.visited:
            self.draw_cell(node.x, node.y, '#85c1e9')
        
        # Draw obstacles
        for (x, y) in self.obstacles:
            self.draw_cell(x, y, '#34495e')
        
        # Draw path
        for node in self.path:
            self.draw_cell(node.x, node.y, '#f39c12')
        
        # Draw start
        if self.start:
            self.draw_cell(self.start.x, self.start.y, '#27ae60')
        
        # Draw goal
        if self.goal:
            self.draw_cell(self.goal.x, self.goal.y, '#e74c3c')
    
    def draw_cell(self, x, y, color):
        x1 = x * self.cell_size + 1
        y1 = y * self.cell_size + 1
        x2 = (x + 1) * self.cell_size - 1
        y2 = (y + 1) * self.cell_size - 1
        self.canvas.create_rectangle(x1, y1, x2, y2, fill=color, outline='')
    
    def set_mode(self, mode):
        self.mode = mode
        status_texts = {
            'start': "Click on grid to set START position",
            'goal': "Click on grid to set GOAL position",
            'obstacle': "Click and drag to add OBSTACLES"
        }
        self.status_label.config(text=status_texts[mode])
    
    def on_canvas_click(self, event):
        x = event.x // self.cell_size
        y = event.y // self.cell_size
        
        if 0 <= x < self.grid_size and 0 <= y < self.grid_size:
            if self.mode == 'start':
                self.start = Node(x, y)
                self.status_label.config(text="Start position set! Now set Goal position.")
                self.draw_grid()
            elif self.mode == 'goal':
                self.goal = Node(x, y)
                self.status_label.config(text="Goal position set! Add obstacles or Find Path.")
                self.draw_grid()
            elif self.mode == 'obstacle':
                if (x, y) not in self.obstacles:
                    self.obstacles.add((x, y))
                    self.draw_grid()
    
    def on_canvas_drag(self, event):
        if self.mode == 'obstacle':
            x = event.x // self.cell_size
            y = event.y // self.cell_size
            if 0 <= x < self.grid_size and 0 <= y < self.grid_size:
                if (x, y) not in self.obstacles:
                    self.obstacles.add((x, y))
                    self.draw_grid()
    
    def heuristic(self, node1, node2):
        # Euclidean distance
        return math.sqrt((node1.x - node2.x)**2 + (node1.y - node2.y)**2)
    
    def get_neighbors(self, node):
        neighbors = []
        # 8-directional movement
        directions = [(-1, -1), (-1, 0), (-1, 1), (0, -1), 
                     (0, 1), (1, -1), (1, 0), (1, 1)]
        
        for dx, dy in directions:
            new_x, new_y = node.x + dx, node.y + dy
            
            if (0 <= new_x < self.grid_size and 
                0 <= new_y < self.grid_size and 
                (new_x, new_y) not in self.obstacles):
                neighbors.append(Node(new_x, new_y))
        
        return neighbors
    
    def reconstruct_path(self, current):
        path = []
        while current:
            path.append(current)
            current = current.parent
        return path[::-1]
    
    def find_path(self):
        if not self.start:
            messagebox.showwarning("Warning", "Please set a START position!")
            return
        
        if not self.goal:
            messagebox.showwarning("Warning", "Please set a GOAL position!")
            return
        
        # Clear previous path and visited
        self.path = []
        self.visited = set()
        
        # A* Algorithm
        open_set = []
        closed_set = set()
        
        self.start.g = 0
        self.start.h = self.heuristic(self.start, self.goal)
        self.start.f = self.start.h
        
        heapq.heappush(open_set, self.start)
        nodes_dict = {(self.start.x, self.start.y): self.start}
        
        while open_set:
            current = heapq.heappop(open_set)
            
            if current.x == self.goal.x and current.y == self.goal.y:
                self.path = self.reconstruct_path(current)
                self.status_label.config(text=f"Path found! Length: {len(self.path)} steps")
                self.draw_grid()
                return
            
            closed_set.add((current.x, current.y))
            self.visited.add(current)
            
            for neighbor in self.get_neighbors(current):
                if (neighbor.x, neighbor.y) in closed_set:
                    continue
                
                # Cost to move to neighbor (diagonal = sqrt(2), straight = 1)
                dx = abs(neighbor.x - current.x)
                dy = abs(neighbor.y - current.y)
                move_cost = math.sqrt(2) if dx and dy else 1
                
                tentative_g = current.g + move_cost
                
                neighbor_key = (neighbor.x, neighbor.y)
                if neighbor_key not in nodes_dict:
                    nodes_dict[neighbor_key] = neighbor
                else:
                    neighbor = nodes_dict[neighbor_key]
                
                if tentative_g < neighbor.g:
                    neighbor.parent = current
                    neighbor.g = tentative_g
                    neighbor.h = self.heuristic(neighbor, self.goal)
                    neighbor.f = neighbor.g + neighbor.h
                    
                    if neighbor not in open_set:
                        heapq.heappush(open_set, neighbor)
            
            self.draw_grid()
            self.master.update()
        
        messagebox.showinfo("No Path", "No path found to the goal!")
        self.status_label.config(text="No path found!")
    
    def clear_grid(self):
        self.start = None
        self.goal = None
        self.obstacles = set()
        self.path = []
        self.visited = set()
        self.mode = 'start'
        self.status_label.config(text="Click 'Set Start' and click on grid")
        self.draw_grid()

if __name__ == "__main__":
    root = tk.Tk()
    app = AStarPathPlanner(root)
    root.mainloop()