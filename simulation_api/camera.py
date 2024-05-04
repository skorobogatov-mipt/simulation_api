



class Camera:
    def __init__(self, model, data, renderer, name):
        self.model = model
        self.data = data
        self.renderer = renderer
        self.name = name
        self.frame = None

    def camera_step(self):
        self.renderer.update_scene(self.data, self.name)
        self.frame = self.renderer.render()

    def get_image(self):
        return self.frame
