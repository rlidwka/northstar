use std::fmt::Debug;
use std::ops::Index;

use glam::IVec2;
use grid::Grid;

pub struct MapGrid<T> {
    grid: Grid<T>,
    offgrid: T,
}

impl<T: Default> MapGrid<T> {
    pub fn new(width: u32, height: u32) -> Self {
        Self {
            grid: Grid::new(height as usize, width as usize),
            offgrid: T::default(),
        }
    }

    pub fn width(&self) -> u32 {
        self.grid.cols() as u32
    }

    pub fn height(&self) -> u32 {
        self.grid.rows() as u32
    }

    // pub fn size(&self) -> UVec2 {
    //     UVec2::new(self.width(), self.height())
    // }

    pub fn get(&self, index: IVec2) -> Option<&T> {
        self.grid.get(index.y, index.x)
    }

    pub fn get_mut(&mut self, index: IVec2) -> Option<&mut T> {
        self.grid.get_mut(index.y, index.x)
    }

    pub fn set(&mut self, index: IVec2, value: T) {
        if let Some(cell) = self.grid.get_mut(index.y, index.x) {
            *cell = value;
        }
    }

    pub fn indexed_iter(&self) -> impl Iterator<Item = (IVec2, &T)> {
        self.grid.indexed_iter().map(|((y, x), value)| (IVec2::new(x as i32, y as i32), value))
    }

    pub fn indexed_iter_mut(&mut self) -> impl Iterator<Item = (IVec2, &mut T)> {
        self.grid.indexed_iter_mut().map(|((y, x), value)| (IVec2::new(x as i32, y as i32), value))
    }
}

impl<T: Default> Index<IVec2> for MapGrid<T> {
    type Output = T;

    fn index(&self, index: IVec2) -> &Self::Output {
        self.get(index).unwrap_or(&self.offgrid)
    }
}

impl<T: Debug> Debug for MapGrid<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.grid.fmt(f)
    }
}
