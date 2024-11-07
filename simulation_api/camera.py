import numpy as np



class Camera:
    def __init__(self, model, data, renderer, name):
        self.model = model
        self.data = data
        self.renderer = renderer
        self.name = name
        self.frame = None
        self.frame_mask = None

    def camera_step(self):
        self.renderer.update_scene(self.data, self.name)
        self.frame = self.renderer.render()

    def camera_mask_step(self, geom_id):
        self.renderer.enable_segmentation_rendering()

        self.renderer.update_scene(self.data, self.name)
        self.frame_mask = self.renderer.render()
        
        geom_ids = self.frame_mask[:, :, 0]
        new_mask = np.where(geom_ids==geom_id, 1, 0)
        
        new_mask = new_mask.astype(np.float64)
        pixels = 255 * new_mask
        self.frame_mask = pixels.astype(np.uint8)
        
        self.renderer.disable_segmentation_rendering()

    def get_image(self):
        return self.frame
    
    def get_image_mask(self):
        return self.frame_mask
