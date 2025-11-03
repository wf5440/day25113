use std::collections::{BinaryHeap, HashMap, HashSet};
use std::cmp::Ordering;
use std::hash::Hash;

// 表示网格中的位置
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Point {
    x: i32,
    y: i32,
}

impl Point {
    fn new(x: i32, y: i32) -> Self {
        Point { x, y }
    }
    
    // 计算曼哈顿距离作为启发式函数
    fn manhattan_distance(&self, other: &Point) -> i32 {
        (self.x - other.x).abs() + (self.y - other.y).abs()
    }
}

// 表示搜索节点
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Node {
    point: Point,
    f_score: i32, // f(n) = g(n) + h(n)
    g_score: i32, // 从起点到当前节点的实际代价
}

impl Ord for Node {
    fn cmp(&self, other: &Self) -> Ordering {
        // BinaryHeap 是最大堆，但我们想要最小 f_score，所以反转比较
        other.f_score.cmp(&self.f_score)
    }
}

impl PartialOrd for Node {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

// A* 算法实现
struct AStar {
    obstacles: HashSet<Point>,
    width: i32,
    height: i32,
}

impl AStar {
    fn new(width: i32, height: i32) -> Self {
        AStar {
            obstacles: HashSet::new(),
            width,
            height,
        }
    }
    
    fn add_obstacle(&mut self, point: Point) {
        self.obstacles.insert(point);
    }
    
    fn is_valid_point(&self, point: &Point) -> bool {
        point.x >= 0 && point.x < self.width && 
        point.y >= 0 && point.y < self.height && 
        !self.obstacles.contains(point)
    }
    
    // 获取相邻的点（上下左右四个方向）
    fn get_neighbors(&self, point: &Point) -> Vec<Point> {
        let directions = [(0, 1), (1, 0), (0, -1), (-1, 0)]; // 上、右、下、左
        let mut neighbors = Vec::new();
        
        for &(dx, dy) in &directions {
            let new_point = Point::new(point.x + dx, point.y + dy);
            if self.is_valid_point(&new_point) {
                neighbors.push(new_point);
            }
        }
        
        neighbors
    }
    
    // A* 搜索算法
    fn find_path(&self, start: Point, goal: Point) -> Option<Vec<Point>> {
        if !self.is_valid_point(&start) || !self.is_valid_point(&goal) {
            return None;
        }
        
        // 开放列表（优先队列）
        let mut open_set = BinaryHeap::new();
        // 记录每个点的来源（用于重建路径）
        let mut came_from = HashMap::new();
        // g_score: 从起点到该点的实际代价
        let mut g_scores = HashMap::new();
        // f_score: g_score + 启发式估计值
        let mut f_scores = HashMap::new();
        
        // 初始化起点
        g_scores.insert(start, 0);
        f_scores.insert(start, start.manhattan_distance(&goal));
        
        open_set.push(Node {
            point: start,
            f_score: f_scores[&start],
            g_score: 0,
        });
        
        while let Some(current) = open_set.pop() {
            let current_point = current.point;
            
            // 如果到达目标点
            if current_point == goal {
                return Some(self.reconstruct_path(came_from, current_point));
            }
            
            // 如果当前点的 g_score 不是最小的（说明有更优路径已经处理过这个点）
            if let Some(&g_score) = g_scores.get(&current_point) {
                if g_score < current.g_score {
                    continue;
                }
            }
            
            for neighbor in self.get_neighbors(&current_point) {
                // 计算从起点经过当前点到邻居的代价
                let tentative_g_score = current.g_score + 1; // 假设每步代价为1
                
                // 如果找到更短的路径
                if tentative_g_score < *g_scores.get(&neighbor).unwrap_or(&i32::MAX) {
                    // 更新路径信息
                    came_from.insert(neighbor, current_point);
                    g_scores.insert(neighbor, tentative_g_score);
                    let f_score = tentative_g_score + neighbor.manhattan_distance(&goal);
                    f_scores.insert(neighbor, f_score);
                    
                    open_set.push(Node {
                        point: neighbor,
                        f_score,
                        g_score: tentative_g_score,
                    });
                }
            }
        }
        
        None // 没有找到路径
    }
    
    // 重建路径
    fn reconstruct_path(&self, came_from: HashMap<Point, Point>, mut current: Point) -> Vec<Point> {
        let mut path = vec![current];
        
        while let Some(&prev) = came_from.get(&current) {
            path.push(prev);
            current = prev;
        }
        
        path.reverse();
        path
    }
}
fn main() {

	let mut astar = AStar::new(10,10);

	for x in 2..8 {
		astar.add_obstacle(Point::new(x,5));
	}
	let start = Point::new(0,0);
	let goal = Point::new(9,9);
	
	println!("寻找从{:?}到{:?}的路径",start,goal);

	match astar.find_path(start,goal) {
		Some(path) => {
			println!("找到路径!路径点:");
			for (i,point) in path.iter().enumerate() {
				println!("{}.({},{})",i+1,point.x,point.y);
			}
			
			visualize_path(&astar,&path,start,goal);
		}
		None => println!("没有找到路径!"),
	}
}

fn visualize_path(astar: &AStar,path: &[Point],start:Point,goal:Point) {

	println!("\n网络可视化:");
	println!("s =起点,G =终点,#=障碍物,*=路径,.=空地");
	for y in 0..astar.height {
		for x in 0..astar.width {
			let point = Point::new(x,y);
			if point == start {

				print!("S");
			}else if point == goal {
				print!("G");
			}else if path.contains(&point) {
				print!("*");
			}else if astar.obstacles.contains(&point) {
				print!("#");
			}else{
				print!(".");
			}
		}
		println!();
	}
	
}
#[cfg(test)]
mod tests {

	use super::*;
	#[test]
	fn test_manhattan_distance() {
		let p1 = Point::new(0,0);
		let p2 = Point::new(3,4);
		assert_eq!(p1.manhattan_distance(&p2),7);
	}
	#[test]
	fn test_simple_path() {

		let astar = AStar::new(5,5);
		let start = Point::new(0,0);
		let goal = Point::new(4,4);

		let path = astar.find_path(start,goal);
		assert!(path.is_some());

		let path_vec = path.unwrap();
		assert_eq!(path_vec[0],start);
		assert_eq!(path_vec[path_vec.len() - 1],goal);
	}

	#[test]
	fn test_blocked_path() {
		let mut astar = AStar::new(3,3);
		
		astar.add_obstacle(Point::new(1,0));
		astar.add_obstacle(Point::new(1,1));
		astar.add_obstacle(Point::new(1,2));

		let start = Point::new(0,0);
		let goal = Point::new(2,0);
		
		let path = astar.find_path(start,goal);
		assert!(path.is_none());

	
	}

	
}



































