from fastapi import FastAPI

app = FastAPI(title="DUMMY Api Server",
              description="Dummy Api Server",
              version="1.0.0",)
# This is launched through the command:
# uvicorn main:app --reload


@app.get("/")
async def root():
    return {"message": "Dummy API Server speaking"}
