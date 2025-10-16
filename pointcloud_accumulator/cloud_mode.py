#!/usr/bin/env python3
"""
Test script to simulate cloud/headless environment behavior
"""
import os
import sys
import subprocess

def simulate_headless():
    """Simulate a headless environment by unsetting DISPLAY"""
    env = os.environ.copy()
    
    # Remove display-related environment variables
    env.pop('DISPLAY', None)
    env.pop('WAYLAND_DISPLAY', None)
    
    # Add SSH simulation (common in cloud environments)
    env['SSH_CLIENT'] = '192.168.1.100 54321 22'
    
    return env

def main():
    if len(sys.argv) < 2:
        print("Usage: python test_cloud_mode.py <pcd_file>")
        sys.exit(1)
    
    pcd_file = sys.argv[1]
    
    print("Testing cloud-friendly visualization in simulated headless mode...")
    print("="*70)
    
    # Run the visualization script with simulated headless environment
    env = simulate_headless()
    
    cmd = [sys.executable, 'visualize_pcd_cloud.py', pcd_file]
    
    try:
        result = subprocess.run(cmd, env=env, capture_output=False, text=True)
        print(f"\nScript completed with exit code: {result.returncode}")
    except Exception as e:
        print(f"Error running script: {e}")

if __name__ == "__main__":
    main()
